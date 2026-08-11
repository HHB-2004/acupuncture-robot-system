from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.linalg import solve
from scipy.special import gammaln, logsumexp
from scipy.stats import norm

# Windows + MKL下，小样本KMeans多线程会产生已知警告；单线程足够。
os.environ.setdefault("OMP_NUM_THREADS", "1")

from sklearn.cluster import KMeans
from sklearn.decomposition import PCA

try:
    import tomllib
except ModuleNotFoundError:
    import tomli as tomllib


@dataclass(frozen=True)
class RepresentationSettings:
    mode: str
    harmonics: int
    resample_points: int
    ridge: float
    renormalize_amplitude: bool
    anchor_endpoints_zero: bool

    @property
    def dimension(self) -> int:
        if self.mode == "direct_points":
            return self.resample_points - 2
        if self.anchor_endpoints_zero:
            return 2 * self.harmonics
        return 1 + 2 * self.harmonics

    @property
    def label(self) -> str:
        if self.mode == "direct_points":
            return "直接相位点"
        return "Fourier"


@dataclass
class TrajectoryRecord:
    split: str
    expert: str
    cycle_id: str
    path: Path
    sha256: str
    phase: np.ndarray
    depth: np.ndarray
    weights: np.ndarray
    reconstruction: np.ndarray
    reconstruction_rmse: float
    original_duration_s: float | None
    aligned_duration_s: float | None
    original_amplitude: float | None
    rise_ratio: float | None


@dataclass
class StudentTMixture:
    mixing_weights: np.ndarray
    means: np.ndarray
    covariances: np.ndarray
    degrees_of_freedom: np.ndarray
    log_likelihood_history: list[float]

    def component_logpdf(self, values: np.ndarray) -> np.ndarray:
        rows = np.atleast_2d(values).astype(float)
        count, dimension = rows.shape
        components = len(self.mixing_weights)
        output = np.empty((count, components), dtype=float)
        for component in range(components):
            covariance = self.covariances[component]
            sign, logdet = np.linalg.slogdet(covariance)
            if sign <= 0:
                raise ValueError("Student-t协方差矩阵不是正定矩阵")
            difference = rows - self.means[component]
            solved = np.linalg.solve(covariance, difference.T).T
            delta = np.sum(difference * solved, axis=1)
            nu = float(self.degrees_of_freedom[component])
            constant = (
                gammaln((nu + dimension) / 2.0)
                - gammaln(nu / 2.0)
                - 0.5
                * (
                    dimension * math.log(nu * math.pi)
                    + logdet
                )
            )
            output[:, component] = constant - (
                (nu + dimension) / 2.0
            ) * np.log1p(delta / nu)
        return output

    def score_samples(self, values: np.ndarray) -> np.ndarray:
        component = self.component_logpdf(values)
        return logsumexp(
            component + np.log(self.mixing_weights)[None, :],
            axis=1,
        )

    def posterior(self, values: np.ndarray) -> np.ndarray:
        joint = self.component_logpdf(values) + np.log(
            self.mixing_weights
        )[None, :]
        return np.exp(joint - logsumexp(joint, axis=1)[:, None])


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "直接相位点或Fourier表示的鲁棒Student-t先验、"
            "阈值校准、"
            "测试筛选与分层ProMP轨迹学习。"
        )
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("pipeline_config.toml"),
    )
    return parser.parse_args()


def load_config(path: Path) -> dict[str, Any]:
    if not path.exists():
        raise FileNotFoundError(f"找不到配置文件：{path.resolve()}")
    with path.open("rb") as file:
        return tomllib.load(file)


def resolve_path(config_path: Path, value: str) -> Path:
    path = Path(value)
    if path.is_absolute():
        return path
    return (config_path.resolve().parent / path).resolve()


def configure_plot(config: dict[str, Any]) -> None:
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams["font.sans-serif"] = config["plot"].get(
        "font_candidates",
        ["Microsoft YaHei", "SimHei", "DejaVu Sans"],
    )


def read_csv(path: Path) -> pd.DataFrame:
    last_error: Exception | None = None
    for encoding in ("utf-8-sig", "utf-8", "gb18030"):
        try:
            return pd.read_csv(path, encoding=encoding)
        except UnicodeDecodeError as error:
            last_error = error
    raise ValueError(f"无法读取{path}：{last_error}")


def optional_value(
    frame: pd.DataFrame, column: str
) -> float | None:
    if column not in frame.columns:
        return None
    value = pd.to_numeric(frame[column], errors="coerce").iloc[0]
    return None if pd.isna(value) else float(value)


def file_hash(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as file:
        while chunk := file.read(1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


def fourier_design(
    phase: np.ndarray,
    harmonics: int,
    anchor_endpoints_zero: bool = False,
) -> np.ndarray:
    columns = (
        []
        if anchor_endpoints_zero
        else [np.ones_like(phase, dtype=float)]
    )
    for harmonic in range(1, harmonics + 1):
        angle = 2.0 * math.pi * harmonic * phase
        cosine = np.cos(angle)
        if anchor_endpoints_zero:
            cosine = cosine - 1.0
        columns.extend((cosine, np.sin(angle)))
    return np.column_stack(columns)


def representation_design(
    phase: np.ndarray,
    settings: RepresentationSettings,
) -> np.ndarray:
    if settings.mode == "direct_points":
        expected_phase = np.linspace(
            0.0, 1.0, settings.resample_points
        )
        if len(phase) != settings.resample_points or not np.allclose(
            phase, expected_phase, atol=1e-12, rtol=0.0
        ):
            raise ValueError(
                "直接相位点表示要求使用配置中的统一重采样相位"
            )
        design = np.zeros(
            (settings.resample_points, settings.dimension),
            dtype=float,
        )
        design[1:-1, :] = np.eye(settings.dimension)
        return design
    if settings.mode == "fourier":
        return fourier_design(
            phase,
            settings.harmonics,
            settings.anchor_endpoints_zero,
        )
    raise ValueError(
        "representation.mode仅支持direct_points或fourier"
    )


def load_trajectory(
    path: Path,
    split: str,
    settings: RepresentationSettings,
) -> TrajectoryRecord:
    frame = read_csv(path)
    required = {"normalized_phase", "normalized_depth"}
    missing = required.difference(frame.columns)
    if missing:
        raise ValueError(
            f"{path}缺少字段：{', '.join(sorted(missing))}"
        )
    raw_phase = pd.to_numeric(
        frame["normalized_phase"], errors="coerce"
    )
    raw_depth = pd.to_numeric(
        frame["normalized_depth"], errors="coerce"
    )
    valid = raw_phase.notna() & raw_depth.notna()
    values = (
        pd.DataFrame(
            {
                "phase": raw_phase[valid].to_numpy(dtype=float),
                "depth": raw_depth[valid].to_numpy(dtype=float),
            }
        )
        .groupby("phase", as_index=False)["depth"]
        .mean()
        .sort_values("phase")
    )
    if len(values) < 5:
        raise ValueError(f"{path}有效点少于5个")
    phase_source = values["phase"].to_numpy(dtype=float)
    depth_source = values["depth"].to_numpy(dtype=float)
    phase_span = float(phase_source[-1] - phase_source[0])
    if phase_span <= 0:
        raise ValueError(f"{path}周期相位范围无效")
    phase_source = (
        phase_source - phase_source[0]
    ) / phase_span
    phase = np.linspace(0.0, 1.0, settings.resample_points)
    depth = np.interp(phase, phase_source, depth_source)
    if settings.renormalize_amplitude:
        minimum = float(np.min(depth))
        amplitude = float(np.max(depth) - minimum)
        if amplitude <= 1e-12:
            raise ValueError(f"{path}归一化幅度接近0")
        depth = (depth - minimum) / amplitude

    design = representation_design(phase, settings)
    if settings.mode == "direct_points":
        depth = depth.copy()
        depth[0] = 0.0
        depth[-1] = 0.0
        weights = depth[1:-1].copy()
    else:
        penalty = np.eye(settings.dimension)
        if not settings.anchor_endpoints_zero:
            penalty[0, 0] = 0.0
        normal = design.T @ design + settings.ridge * penalty
        weights = solve(
            normal, design.T @ depth, assume_a="pos"
        )
    reconstruction = design @ weights
    rmse = float(
        np.sqrt(np.mean((depth - reconstruction) ** 2))
    )
    expert = (
        str(frame["source"].iloc[0])
        if "source" in frame.columns
        else path.parent.name
    )
    cycle_id = (
        str(frame["cycle_id"].iloc[0])
        if "cycle_id" in frame.columns
        else path.stem
    )
    return TrajectoryRecord(
        split=split,
        expert=expert,
        cycle_id=cycle_id,
        path=path,
        sha256=file_hash(path),
        phase=phase,
        depth=depth,
        weights=weights,
        reconstruction=reconstruction,
        reconstruction_rmse=rmse,
        original_duration_s=optional_value(
            frame, "original_duration_s"
        ),
        aligned_duration_s=optional_value(
            frame, "aligned_duration_s"
        ),
        original_amplitude=optional_value(
            frame, "original_amplitude"
        ),
        rise_ratio=optional_value(frame, "rise_ratio"),
    )


def discover_records(
    directory: Path,
    split: str,
    settings: RepresentationSettings,
) -> list[TrajectoryRecord]:
    files = sorted(directory.rglob("*.csv"))
    if not files:
        raise FileNotFoundError(f"{directory}下没有CSV文件")
    return [
        load_trajectory(path, split, settings)
        for path in files
    ]


def regularize_covariance(
    covariance: np.ndarray,
    shrinkage: float,
    regularization: float,
) -> np.ndarray:
    matrix = np.atleast_2d(covariance).astype(float)
    matrix = 0.5 * (matrix + matrix.T)
    diagonal = np.diag(np.diag(matrix))
    matrix = (1.0 - shrinkage) * matrix + shrinkage * diagonal
    eigenvalues, eigenvectors = np.linalg.eigh(matrix)
    eigenvalues = np.maximum(eigenvalues, regularization)
    return (eigenvectors * eigenvalues) @ eigenvectors.T


def weighted_covariance(
    values: np.ndarray,
    weights: np.ndarray,
    mean: np.ndarray,
) -> np.ndarray:
    difference = values - mean
    return (
        (difference.T * weights) @ difference
        / max(float(np.sum(weights)), 1e-12)
    )


def fit_student_t_mixture(
    values: np.ndarray,
    components: int,
    degrees_of_freedom: float,
    max_iter: int,
    tolerance: float,
    regularization: float,
    shrinkage: float,
    random_state: int,
) -> StudentTMixture:
    values = np.asarray(values, dtype=float)
    count, dimension = values.shape
    if count < components * 2:
        raise ValueError(
            f"{count}条先验不足以稳定初始化{components}个分量；"
            "每分量至少需要2条"
        )
    labels = KMeans(
        n_clusters=components,
        n_init=20,
        random_state=random_state,
    ).fit_predict(values)
    global_mean = np.mean(values, axis=0)
    global_covariance = regularize_covariance(
        np.cov(values, rowvar=False, ddof=1),
        shrinkage,
        regularization,
    )
    mixing = np.empty(components, dtype=float)
    means = np.empty((components, dimension), dtype=float)
    covariances = np.empty(
        (components, dimension, dimension), dtype=float
    )
    for component in range(components):
        subset = values[labels == component]
        mixing[component] = len(subset) / count
        means[component] = (
            np.mean(subset, axis=0)
            if len(subset)
            else global_mean
        )
        covariance = (
            np.cov(subset, rowvar=False, ddof=1)
            if len(subset) > 1
            else global_covariance
        )
        covariances[component] = regularize_covariance(
            covariance, shrinkage, regularization
        )
    model = StudentTMixture(
        mixing_weights=mixing / np.sum(mixing),
        means=means,
        covariances=covariances,
        degrees_of_freedom=np.full(
            components, degrees_of_freedom, dtype=float
        ),
        log_likelihood_history=[],
    )

    previous = -np.inf
    for _ in range(max_iter):
        component_logpdf = model.component_logpdf(values)
        joint = component_logpdf + np.log(
            model.mixing_weights
        )[None, :]
        normalizer = logsumexp(joint, axis=1)
        responsibility = np.exp(joint - normalizer[:, None])
        log_likelihood = float(np.sum(normalizer))
        model.log_likelihood_history.append(log_likelihood)

        for component in range(components):
            covariance = model.covariances[component]
            difference = values - model.means[component]
            solved = np.linalg.solve(
                covariance, difference.T
            ).T
            delta = np.sum(difference * solved, axis=1)
            nu = model.degrees_of_freedom[component]
            latent_scale = (nu + dimension) / (nu + delta)
            resp = responsibility[:, component]
            effective = float(np.sum(resp))
            weighted = resp * latent_scale
            denominator = max(float(np.sum(weighted)), 1e-12)
            new_mean = np.sum(
                values * weighted[:, None], axis=0
            ) / denominator
            new_covariance = weighted_covariance(
                values, weighted, new_mean
            )
            model.means[component] = new_mean
            model.covariances[component] = (
                regularize_covariance(
                    new_covariance,
                    shrinkage,
                    regularization,
                )
            )
            model.mixing_weights[component] = max(
                effective / count, 1e-8
            )
        model.mixing_weights /= np.sum(model.mixing_weights)
        if np.isfinite(previous) and abs(
            log_likelihood - previous
        ) <= tolerance * (1.0 + abs(previous)):
            break
        previous = log_likelihood
    return model


def manifest_frame(
    records: list[TrajectoryRecord],
) -> pd.DataFrame:
    return pd.DataFrame(
        [
            {
                "split": item.split,
                "expert": item.expert,
                "cycle_id": item.cycle_id,
                "source_file": str(item.path),
                "sha256": item.sha256,
                "representation_reconstruction_rmse": (
                    item.reconstruction_rmse
                ),
                "original_duration_s": item.original_duration_s,
                "aligned_duration_s": item.aligned_duration_s,
                "original_amplitude": item.original_amplitude,
                "rise_ratio": item.rise_ratio,
            }
            for item in records
        ]
    )


def audit_splits(
    records: list[TrajectoryRecord],
    output_dir: Path,
) -> pd.DataFrame:
    output_dir.mkdir(parents=True, exist_ok=True)
    manifest = manifest_frame(records)
    manifest.to_csv(
        output_dir / "split_manifest.csv",
        index=False,
        encoding="utf-8-sig",
    )
    duplicated_hashes = set(
        manifest.loc[
            manifest.duplicated("sha256", keep=False), "sha256"
        ]
    )
    duplicates = (
        manifest[manifest["sha256"].isin(duplicated_hashes)]
        .sort_values(["sha256", "split"])
        .reset_index(drop=True)
    )
    duplicates.to_csv(
        output_dir / "cross_split_duplicates.csv",
        index=False,
        encoding="utf-8-sig",
    )
    split_sets = (
        manifest.groupby("sha256")["split"]
        .agg(lambda values: set(values))
    )
    cross_split_hashes = [
        digest
        for digest, splits in split_sets.items()
        if len(splits) > 1
    ]
    summary = {
        "total_files": int(len(manifest)),
        "split_counts": {
            key: int(value)
            for key, value in manifest["split"]
            .value_counts()
            .to_dict()
            .items()
        },
        "cross_split_duplicate_trajectories": int(
            len(cross_split_hashes)
        ),
        "test_is_strictly_independent": (
            len(cross_split_hashes) == 0
        ),
        "duplicates_excluded": False,
        "warning": (
            "按用户要求未剔除重复轨迹；存在跨集合重复时，"
            "测试结果不能解释为严格独立泛化性能。"
        ),
    }
    (output_dir / "audit_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    return duplicates


def coefficient_frame(
    records: list[TrajectoryRecord],
) -> pd.DataFrame:
    rows = []
    for item in records:
        row: dict[str, Any] = {
            "split": item.split,
            "expert": item.expert,
            "cycle_id": item.cycle_id,
            "source_file": str(item.path),
            "sha256": item.sha256,
            "reconstruction_rmse": item.reconstruction_rmse,
        }
        row.update(
            {
                f"w_{index:02d}": value
                for index, value in enumerate(item.weights)
            }
        )
        rows.append(row)
    return pd.DataFrame(rows)


def score_frame(
    records: list[TrajectoryRecord],
    model: StudentTMixture,
    calibration_scores: np.ndarray | None = None,
    threshold: float | None = None,
) -> pd.DataFrame:
    weights = np.vstack([item.weights for item in records])
    scores = model.score_samples(weights)
    posterior = model.posterior(weights)
    rows: list[dict[str, Any]] = []
    for index, item in enumerate(records):
        row: dict[str, Any] = {
            "split": item.split,
            "expert": item.expert,
            "cycle_id": item.cycle_id,
            "source_file": str(item.path),
            "sha256": item.sha256,
            "quality_log_likelihood": float(scores[index]),
            "dominant_component": int(
                np.argmax(posterior[index]) + 1
            ),
            "dominant_component_posterior": float(
                np.max(posterior[index])
            ),
            "representation_reconstruction_rmse": (
                item.reconstruction_rmse
            ),
        }
        for component, value in enumerate(
            posterior[index], start=1
        ):
            row[f"component_{component}_posterior"] = float(
                value
            )
        if calibration_scores is not None:
            row["conformal_compatibility_p"] = float(
                (
                    1
                    + np.sum(calibration_scores <= scores[index])
                )
                / (len(calibration_scores) + 1)
            )
        if threshold is not None:
            row["acceptance_threshold"] = threshold
            row["accepted"] = bool(scores[index] >= threshold)
        rows.append(row)
    return pd.DataFrame(rows)


def save_mixture(
    model: StudentTMixture,
    settings: RepresentationSettings,
    output_dir: Path,
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    np.savez(
        output_dir / "student_t_mixture_prior.npz",
        mixing_weights=model.mixing_weights,
        means=model.means,
        covariances=model.covariances,
        degrees_of_freedom=model.degrees_of_freedom,
        representation_mode=settings.mode,
        harmonics=settings.harmonics,
        resample_points=settings.resample_points,
    )
    summary = {
        "components": int(len(model.mixing_weights)),
        "representation_mode": settings.mode,
        "resample_points": settings.resample_points,
        "coefficient_dimension": int(settings.dimension),
        "mixing_weights": model.mixing_weights.tolist(),
        "degrees_of_freedom": (
            model.degrees_of_freedom.tolist()
        ),
        "iterations": len(model.log_likelihood_history),
        "final_training_log_likelihood": float(
            model.log_likelihood_history[-1]
        ),
    }
    (output_dir / "student_t_mixture_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    pd.DataFrame(
        {
            "iteration": np.arange(
                1, len(model.log_likelihood_history) + 1
            ),
            "training_log_likelihood": (
                model.log_likelihood_history
            ),
        }
    ).to_csv(
        output_dir / "em_log_likelihood.csv",
        index=False,
        encoding="utf-8-sig",
    )


def constrain_full_cycle(trajectory: np.ndarray) -> np.ndarray:
    """Apply only weak whole-cycle constraints without phase splitting."""
    constrained = np.asarray(trajectory, dtype=float).copy()
    constrained = np.clip(constrained, 0.0, 1.0)
    constrained[0], constrained[-1] = 0.0, 0.0
    maximum = float(np.max(constrained))
    if maximum > 1e-12:
        constrained /= maximum
    return constrained


def hierarchical_promp(
    records: list[TrajectoryRecord],
    shrinkage: float,
    regularization: float,
    confidence_level: float,
    predictive_samples: int,
    random_state: int,
) -> dict[str, Any]:
    if len(records) < 2:
        raise ValueError("通过测试周期少于2条，无法学习ProMP")
    if predictive_samples < 100:
        raise ValueError("predictive_samples不能少于100")
    weights = np.vstack([item.weights for item in records])
    weight_dimension = weights.shape[1]
    population_mean = np.mean(weights, axis=0)
    experts = sorted({item.expert for item in records})
    expert_effects: dict[str, np.ndarray] = {}
    within_residuals: list[np.ndarray] = []
    between_accumulator = np.zeros(
        (weight_dimension, weight_dimension), dtype=float
    )
    expert_counts: dict[str, int] = {}
    expert_array = np.asarray([item.expert for item in records])
    for expert in experts:
        subset = weights[expert_array == expert]
        expert_mean = np.mean(subset, axis=0)
        effect = expert_mean - population_mean
        expert_effects[expert] = effect
        expert_counts[expert] = len(subset)
        between_accumulator += len(subset) * np.outer(
            effect, effect
        )
        within_residuals.extend(subset - expert_mean)
    between_covariance = between_accumulator / len(records)
    residual_matrix = np.vstack(within_residuals)
    within_covariance = (
        residual_matrix.T @ residual_matrix / len(records)
    )
    between_covariance = regularize_covariance(
        between_covariance, shrinkage, regularization
    )
    within_covariance = regularize_covariance(
        within_covariance, shrinkage, regularization
    )
    total_covariance = regularize_covariance(
        between_covariance + within_covariance,
        shrinkage,
        regularization,
    )
    phase = records[0].phase
    mean_trajectory_raw = np.concatenate(
        ([0.0], population_mean, [0.0])
    )
    mean_trajectory = constrain_full_cycle(
        mean_trajectory_raw
    )

    rng = np.random.default_rng(random_state)
    sampled_weights = rng.multivariate_normal(
        population_mean,
        total_covariance,
        size=predictive_samples,
        method="eigh",
    )
    sampled_trajectories = np.empty(
        (predictive_samples, len(phase)), dtype=float
    )
    for index, sample in enumerate(sampled_weights):
        sampled_trajectories[index] = constrain_full_cycle(
            np.concatenate(([0.0], sample, [0.0]))
        )

    tail_probability = (1.0 - confidence_level) / 2.0
    lower = np.quantile(
        sampled_trajectories, tail_probability, axis=0
    )
    upper = np.quantile(
        sampled_trajectories, 1.0 - tail_probability, axis=0
    )
    standard_deviation = np.std(
        sampled_trajectories, axis=0, ddof=1
    )
    weight_names = [
        f"phase_{index:02d}"
        for index in range(1, len(phase) - 1)
    ]
    return {
        "model_kind": "full_cycle_direct_weakly_constrained_hierarchical_promp",
        "population_mean": population_mean,
        "between_covariance": between_covariance,
        "within_covariance": within_covariance,
        "total_covariance": total_covariance,
        "expert_effects": expert_effects,
        "expert_counts": expert_counts,
        "phase": phase,
        "mean_trajectory_raw": mean_trajectory_raw,
        "mean_trajectory": mean_trajectory,
        "standard_deviation": standard_deviation,
        "lower": lower,
        "upper": upper,
        "confidence_level": confidence_level,
        "sampled_trajectories": sampled_trajectories,
        "predictive_samples": predictive_samples,
        "constraint_kind": "zero_endpoints_clip_unit_range_peak_normalization",
        "weight_names": weight_names,
    }


def save_promp(
    result: dict[str, Any],
    records: list[TrajectoryRecord],
    settings: RepresentationSettings,
    output_dir: Path,
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    np.savez(
        output_dir / "hierarchical_promp_distribution.npz",
        model_kind=result["model_kind"],
        population_mean=result["population_mean"],
        between_covariance=result["between_covariance"],
        within_covariance=result["within_covariance"],
        total_covariance=result["total_covariance"],
        phase=result["phase"],
        mean_trajectory_raw=result["mean_trajectory_raw"],
        mean_trajectory=result["mean_trajectory"],
        sampled_trajectories=result["sampled_trajectories"],
        constraint_kind=result["constraint_kind"],
        representation_mode=settings.mode,
        harmonics=settings.harmonics,
        resample_points=settings.resample_points,
        anchor_endpoints_zero=settings.anchor_endpoints_zero,
    )
    phase = result["phase"]
    trajectory = pd.DataFrame(
        {
            "normalized_phase": phase,
            "mean_normalized_depth_raw": (
                result["mean_trajectory_raw"]
            ),
            "mean_normalized_depth": result["mean_trajectory"],
            "standard_deviation": result["standard_deviation"],
            "lower_predictive_95": result["lower"],
            "upper_predictive_95": result["upper"],
            "lower_confidence_raw": result["lower"],
            "upper_confidence_raw": result["upper"],
            "lower_confidence_clipped": np.clip(
                result["lower"], 0.0, 1.0
            ),
            "upper_confidence_clipped": np.clip(
                result["upper"], 0.0, 1.0
            ),
            "accepted_cycles": len(records),
            "contributing_experts": len(
                result["expert_effects"]
            ),
        }
    )
    trajectory.to_csv(
        output_dir / "population_promp_trajectory.csv",
        index=False,
        encoding="utf-8-sig",
    )
    coefficient_names = result["weight_names"]
    effect_rows = []
    for expert, effect in result["expert_effects"].items():
        row: dict[str, Any] = {
            "expert": expert,
            "accepted_cycles": result["expert_counts"][expert],
        }
        row.update(
            dict(zip(coefficient_names, effect, strict=True))
        )
        effect_rows.append(row)
    pd.DataFrame(effect_rows).to_csv(
        output_dir / "expert_random_effects.csv",
        index=False,
        encoding="utf-8-sig",
    )
    pd.DataFrame(
        result["between_covariance"],
        index=coefficient_names,
        columns=coefficient_names,
    ).to_csv(
        output_dir / "between_expert_covariance.csv",
        encoding="utf-8-sig",
    )
    pd.DataFrame(
        result["within_covariance"],
        index=coefficient_names,
        columns=coefficient_names,
    ).to_csv(
        output_dir / "within_expert_covariance.csv",
        encoding="utf-8-sig",
    )
    pd.DataFrame(
        result["total_covariance"],
        index=coefficient_names,
        columns=coefficient_names,
    ).to_csv(
        output_dir / "population_weight_covariance.csv",
        encoding="utf-8-sig",
    )


def plot_split_overview(
    split_records: dict[str, list[TrajectoryRecord]],
    technique_name: str,
    output_path: Path,
    dpi: int,
) -> None:
    figure, axes = plt.subplots(1, 3, figsize=(19, 5.8), sharey=True)
    titles = {
        "prior": "先验训练集",
        "calibration": "阈值校准集",
        "test": "测试集",
    }
    for axis, (split, records) in zip(
        axes, split_records.items(), strict=True
    ):
        for item in records:
            axis.plot(
                item.phase,
                item.depth,
                linewidth=0.9,
                alpha=0.45,
            )
        axis.set(
            xlim=(0.0, 1.0),
            ylim=(-0.03, 1.05),
            xlabel="单位周期相位",
            title=f"{titles[split]}（{len(records)}条）",
        )
        axis.grid(alpha=0.2)
    axes[0].set_ylabel("单位幅度")
    figure.suptitle(f"{technique_name}｜数据划分")
    figure.tight_layout()
    figure.savefig(output_path, dpi=dpi, bbox_inches="tight")
    plt.close(figure)


def plot_prior_reconstruction(
    records: list[TrajectoryRecord],
    settings: RepresentationSettings,
    technique_name: str,
    output_path: Path,
    dpi: int,
) -> None:
    columns = min(3, len(records))
    rows = int(math.ceil(len(records) / columns))
    figure, axes = plt.subplots(
        rows,
        columns,
        figsize=(5.7 * columns, 4.5 * rows),
        sharex=True,
        squeeze=False,
    )
    flat_axes = list(axes.flat)
    for axis, item in zip(flat_axes, records):
        axis.plot(
            item.phase,
            item.depth,
            color="#60a5fa",
            linewidth=1.5,
            label="单位周期",
        )
        axis.plot(
            item.phase,
            item.reconstruction,
            color="#111827",
            linewidth=2.0,
            label=f"{settings.label}重建",
        )
        axis.set_title(
            f"{item.expert}-{item.cycle_id}｜"
            f"RMSE={item.reconstruction_rmse:.4f}"
        )
        axis.grid(alpha=0.2)
    for axis in flat_axes[len(records) :]:
        axis.set_visible(False)
    axes[0, 0].legend()
    for axis in axes[-1]:
        axis.set_xlabel("单位周期相位")
    for axis in axes[:, 0]:
        axis.set_ylabel("单位幅度")
    figure.suptitle(
        f"{technique_name}｜先验{settings.label}表示重建"
    )
    figure.tight_layout()
    figure.savefig(output_path, dpi=dpi, bbox_inches="tight")
    plt.close(figure)


def plot_calibration(
    prior_scores: np.ndarray,
    calibration_scores: np.ndarray,
    threshold: float,
    technique_name: str,
    output_path: Path,
    dpi: int,
) -> None:
    figure, axis = plt.subplots(figsize=(10.5, 6.2))
    axis.scatter(
        np.arange(1, len(prior_scores) + 1),
        prior_scores,
        color="#2563eb",
        s=55,
        label="先验训练集",
    )
    offset = len(prior_scores)
    axis.scatter(
        np.arange(1, len(calibration_scores) + 1) + offset,
        calibration_scores,
        color="#059669",
        s=55,
        label="合格阈值校准集",
    )
    axis.axhline(
        threshold,
        color="#dc2626",
        linestyle="--",
        linewidth=2,
        label=f"校准阈值 {threshold:.3f}",
    )
    axis.set(
        xlabel="样本序号",
        ylabel="Student-t混合对数似然（越高越符合）",
        title=f"{technique_name}｜质量似然阈值校准",
    )
    axis.grid(alpha=0.2)
    axis.legend()
    figure.tight_layout()
    figure.savefig(output_path, dpi=dpi, bbox_inches="tight")
    plt.close(figure)


def plot_embedding(
    records: list[TrajectoryRecord],
    score_table: pd.DataFrame,
    settings: RepresentationSettings,
    output_path: Path,
    dpi: int,
) -> None:
    matrix = np.vstack([item.weights for item in records])
    coordinates = PCA(n_components=2).fit_transform(matrix)
    figure, axis = plt.subplots(figsize=(10.5, 7.0))
    styles = {
        "prior": ("#2563eb", "o", "先验"),
        "calibration": ("#059669", "s", "校准"),
        "test_accepted": ("#7c3aed", "^", "测试通过"),
        "test_rejected": ("#94a3b8", "x", "测试拒绝"),
    }
    accepted_map = {
        str(row.sha256): bool(row.accepted)
        for row in score_table.itertuples(index=False)
    }
    categories = []
    for item in records:
        if item.split != "test":
            categories.append(item.split)
        else:
            categories.append(
                "test_accepted"
                if accepted_map[item.sha256]
                else "test_rejected"
            )
    categories_array = np.asarray(categories)
    for category, (color, marker, label) in styles.items():
        mask = categories_array == category
        if np.any(mask):
            axis.scatter(
                coordinates[mask, 0],
                coordinates[mask, 1],
                c=color,
                marker=marker,
                s=58,
                alpha=0.82,
                label=label,
            )
    axis.set(
        xlabel=f"{settings.label}权重主成分1",
        ylabel=f"{settings.label}权重主成分2",
        title=f"{settings.label}权重空间及测试筛选",
    )
    axis.grid(alpha=0.2)
    axis.legend()
    figure.tight_layout()
    figure.savefig(output_path, dpi=dpi, bbox_inches="tight")
    plt.close(figure)


def plot_test_screening(
    records: list[TrajectoryRecord],
    scores: pd.DataFrame,
    threshold: float,
    technique_name: str,
    output_path: Path,
    dpi: int,
) -> None:
    accepted_map = {
        str(row.sha256): bool(row.accepted)
        for row in scores.itertuples(index=False)
    }
    figure, axes = plt.subplots(1, 2, figsize=(18, 6.5))
    for accepted, color, label in (
        (False, "#94a3b8", "拒绝"),
        (True, "#2563eb", "通过"),
    ):
        subset = scores.loc[
            scores["accepted"] == accepted,
            "quality_log_likelihood",
        ]
        if len(subset):
            axes[0].hist(
                subset,
                bins=14,
                alpha=0.72,
                color=color,
                label=label,
            )
    axes[0].axvline(
        threshold,
        color="#dc2626",
        linestyle="--",
        linewidth=2,
        label=f"阈值 {threshold:.3f}",
    )
    axes[0].set(
        xlabel="Student-t混合对数似然",
        ylabel="周期数量",
        title="测试周期质量分布",
    )
    axes[0].grid(alpha=0.2)
    axes[0].legend()
    for item in records:
        accepted = accepted_map[item.sha256]
        axes[1].plot(
            item.phase,
            item.depth,
            color="#2563eb" if accepted else "#cbd5e1",
            alpha=0.45 if accepted else 0.20,
            linewidth=1.0 if accepted else 0.7,
        )
    axes[1].set(
        xlim=(0.0, 1.0),
        ylim=(-0.03, 1.05),
        xlabel="单位周期相位",
        ylabel="单位幅度",
        title=(
            f"通过{int(scores['accepted'].sum())}/"
            f"{len(scores)}条测试周期"
        ),
    )
    axes[1].grid(alpha=0.2)
    figure.suptitle(f"{technique_name}｜鲁棒Student-t先验筛选")
    figure.tight_layout()
    figure.savefig(output_path, dpi=dpi, bbox_inches="tight")
    plt.close(figure)


def plot_promp(
    records: list[TrajectoryRecord],
    result: dict[str, Any],
    technique_name: str,
    output_path: Path,
    dpi: int,
) -> None:
    figure, axis = plt.subplots(figsize=(12.5, 7.0))
    color_map = plt.get_cmap("tab10")
    experts = sorted({item.expert for item in records})
    colors = {
        expert: color_map(index % 10)
        for index, expert in enumerate(experts)
    }
    labeled: set[str] = set()
    for item in records:
        label = (
            item.expert if item.expert not in labeled else None
        )
        labeled.add(item.expert)
        axis.plot(
            item.phase,
            item.depth,
            color=colors[item.expert],
            alpha=0.25,
            linewidth=0.9,
            label=label,
        )
    phase = result["phase"]
    display_lower = np.maximum(result["lower"], 0.0)
    display_upper = result["upper"]
    upper_limit = max(
        1.05,
        float(np.nanmax(display_upper)) * 1.05,
    )
    axis.fill_between(
        phase,
        display_lower,
        display_upper,
        color="#111827",
        alpha=0.16,
        label=(
            f"{int(result['confidence_level'] * 100)}%"
            "约束后验预测带"
        ),
    )
    axis.plot(
        phase,
        display_upper,
        color="#dc2626",
        linestyle="--",
        linewidth=1.8,
        label="95%预测带上界",
    )
    axis.plot(
        phase,
        np.clip(result["mean_trajectory"], 0.0, 1.0),
        color="#111827",
        linewidth=3.0,
        label="分层ProMP群体均值",
    )
    axis.set(
        xlim=(0.0, 1.0),
        ylim=(0.0, upper_limit),
        xlabel="单位周期相位",
        ylabel="单位幅度",
        title=(
            f"{technique_name}｜完整周期直接建模分层ProMP"
            f"（{len(records)}周期，{len(experts)}专家）"
        ),
    )
    axis.grid(alpha=0.2)
    axis.legend(ncol=2)
    figure.tight_layout()
    figure.savefig(output_path, dpi=dpi, bbox_inches="tight")
    plt.close(figure)


def plot_promp_samples(
    result: dict[str, Any],
    settings: RepresentationSettings,
    sample_count: int,
    random_state: int,
    technique_name: str,
    output_path: Path,
    dpi: int,
) -> None:
    del settings, random_state
    trajectories = result["sampled_trajectories"][:sample_count]
    figure, axis = plt.subplots(figsize=(12, 6.8))
    for trajectory in trajectories:
        axis.plot(
            result["phase"],
            trajectory,
            color="#7c3aed",
            alpha=0.18,
            linewidth=0.9,
        )
    axis.plot(
        result["phase"],
        result["mean_trajectory"],
        color="#111827",
        linewidth=3,
        label="群体均值",
    )
    axis.set(
        xlim=(0.0, 1.0),
        xlabel="单位周期相位",
        ylabel="单位幅度",
        title=(
            f"{technique_name}｜完整周期弱约束ProMP随机生成"
            f"{sample_count}条单位轨迹"
        ),
    )
    axis.grid(alpha=0.2)
    axis.legend()
    figure.tight_layout()
    figure.savefig(output_path, dpi=dpi, bbox_inches="tight")
    plt.close(figure)


def plot_full_cycle_components(
    records: list[TrajectoryRecord],
    result: dict[str, Any],
    technique_name: str,
    output_path: Path,
    dpi: int,
) -> None:
    figure, axes = plt.subplots(1, 2, figsize=(15.5, 6.0))
    for record in records:
        axes[0].plot(
            record.phase,
            record.depth,
            color="#60a5fa",
            alpha=0.22,
            linewidth=0.8,
        )
    axes[0].plot(
        result["phase"],
        result["mean_trajectory"],
        color="#111827",
        linewidth=3.0,
        label="完整周期群体均值",
    )
    axes[0].set(
        xlim=(0.0, 1.0),
        ylim=(0.0, 1.05),
        xlabel="单位周期相位",
        ylabel="单位幅度",
        title="不拆分阶段的通过周期与群体均值",
    )
    axes[0].grid(alpha=0.2)
    axes[0].legend()

    interior_phase = result["phase"][1:-1]
    between_sd = np.sqrt(
        np.maximum(np.diag(result["between_covariance"]), 0.0)
    )
    within_sd = np.sqrt(
        np.maximum(np.diag(result["within_covariance"]), 0.0)
    )
    total_sd = np.sqrt(
        np.maximum(np.diag(result["total_covariance"]), 0.0)
    )
    axes[1].plot(
        interior_phase,
        between_sd,
        linewidth=2.0,
        label="专家间标准差",
    )
    axes[1].plot(
        interior_phase,
        within_sd,
        linewidth=2.0,
        label="专家内标准差",
    )
    axes[1].plot(
        interior_phase,
        total_sd,
        color="#111827",
        linewidth=2.8,
        label="总体标准差",
    )
    axes[1].set(
        xlim=(0.0, 1.0),
        xlabel="单位周期相位",
        ylabel="权重标准差",
        title="完整周期层次方差分解",
    )
    axes[1].grid(alpha=0.2)
    axes[1].legend()
    figure.suptitle(f"{technique_name}｜完整周期直接建模分层ProMP")
    figure.tight_layout()
    figure.savefig(output_path, dpi=dpi, bbox_inches="tight")
    plt.close(figure)


def run(config_path: Path) -> None:
    config = load_config(config_path)
    configure_plot(config)
    project = config["project"]
    data_cfg = config["data"]
    representation_cfg = config.get(
        "representation", config.get("fourier", {})
    )
    mixture_cfg = config["student_t_mixture"]
    calibration_cfg = config["calibration"]
    promp_cfg = config["hierarchical_promp"]
    technique_name = str(project["technique_name"])
    data_root = resolve_path(
        config_path, str(project["data_root"])
    )
    output_root = resolve_path(
        config_path, str(project["output_root"])
    )
    output_root.mkdir(parents=True, exist_ok=True)
    representation_mode = str(
        representation_cfg.get("mode", "fourier")
    ).strip().lower()
    settings = RepresentationSettings(
        mode=representation_mode,
        harmonics=int(
            representation_cfg.get("harmonics", 5)
        ),
        resample_points=int(
            representation_cfg.get("resample_points", 201)
        ),
        ridge=float(representation_cfg.get("ridge", 1e-6)),
        renormalize_amplitude=bool(
            representation_cfg.get(
                "renormalize_amplitude", True
            )
        ),
        anchor_endpoints_zero=bool(
            representation_cfg.get(
                "anchor_endpoints_zero", True
            )
        ),
    )
    if settings.mode not in {"direct_points", "fourier"}:
        raise ValueError(
            "representation.mode仅支持direct_points或fourier"
        )
    if settings.resample_points < 5:
        raise ValueError(
            "representation.resample_points不能少于5"
        )
    split_records = {
        "prior": discover_records(
            data_root / str(data_cfg["prior_dir"]),
            "prior",
            settings,
        ),
        "calibration": discover_records(
            data_root / str(data_cfg["calibration_dir"]),
            "calibration",
            settings,
        ),
        "test": discover_records(
            data_root / str(data_cfg["test_dir"]),
            "test",
            settings,
        ),
    }
    all_records = [
        item
        for records in split_records.values()
        for item in records
    ]
    duplicates = audit_splits(
        all_records, output_root / "00_audit"
    )
    exclude_duplicates = bool(
        data_cfg.get("exclude_cross_split_duplicates", False)
    )
    if exclude_duplicates:
        forbidden = {
            item.sha256
            for item in (
                split_records["prior"]
                + split_records["calibration"]
            )
        }
        split_records["test"] = [
            item
            for item in split_records["test"]
            if item.sha256 not in forbidden
        ]
    coefficient_frame(all_records).to_csv(
        output_root / "trajectory_weights_all_splits.csv",
        index=False,
        encoding="utf-8-sig",
    )
    prior_records = split_records["prior"]
    calibration_records = split_records["calibration"]
    test_records = split_records["test"]
    prior_values = np.vstack(
        [item.weights for item in prior_records]
    )
    model = fit_student_t_mixture(
        prior_values,
        components=int(mixture_cfg.get("components", 2)),
        degrees_of_freedom=float(
            mixture_cfg.get("degrees_of_freedom", 4.0)
        ),
        max_iter=int(mixture_cfg.get("max_iter", 500)),
        tolerance=float(
            mixture_cfg.get("tolerance", 1e-7)
        ),
        regularization=float(
            mixture_cfg.get(
                "covariance_regularization", 1e-4
            )
        ),
        shrinkage=float(
            mixture_cfg.get("covariance_shrinkage", 0.6)
        ),
        random_state=int(
            mixture_cfg.get("random_state", 42)
        ),
    )
    prior_dir = output_root / "01_student_t_prior"
    save_mixture(model, settings, prior_dir)
    prior_scores_table = score_frame(prior_records, model)
    prior_scores_table.to_csv(
        prior_dir / "prior_training_scores.csv",
        index=False,
        encoding="utf-8-sig",
    )
    calibration_scores_table = score_frame(
        calibration_records, model
    )
    calibration_scores = calibration_scores_table[
        "quality_log_likelihood"
    ].to_numpy(dtype=float)
    lower_quantile = float(
        calibration_cfg.get("lower_quantile", 0.1)
    )
    if not 0.0 <= lower_quantile < 1.0:
        raise ValueError(
            "calibration.lower_quantile必须位于[0,1)"
        )
    threshold = float(
        np.quantile(
            calibration_scores,
            lower_quantile,
            method="linear",
        )
    )
    calibration_scores_table["acceptance_threshold"] = (
        threshold
    )
    calibration_scores_table["accepted"] = (
        calibration_scores >= threshold
    )
    calibration_dir = output_root / "02_calibration"
    calibration_dir.mkdir(parents=True, exist_ok=True)
    calibration_scores_table.to_csv(
        calibration_dir / "calibration_scores.csv",
        index=False,
        encoding="utf-8-sig",
    )
    calibration_summary = {
        "qualified_calibration_cycles": len(
            calibration_records
        ),
        "lower_quantile": lower_quantile,
        "quality_log_likelihood_threshold": threshold,
        "calibration_accept_count": int(
            np.sum(calibration_scores >= threshold)
        ),
        "calibration_accept_rate": float(
            np.mean(calibration_scores >= threshold)
        ),
        "decision_rule": (
            "quality_log_likelihood >= threshold"
        ),
    }
    (
        calibration_dir / "calibration_threshold.json"
    ).write_text(
        json.dumps(
            calibration_summary, ensure_ascii=False, indent=2
        ),
        encoding="utf-8",
    )
    test_scores = score_frame(
        test_records,
        model,
        calibration_scores=calibration_scores,
        threshold=threshold,
    )
    test_dir = output_root / "03_test_screening"
    test_dir.mkdir(parents=True, exist_ok=True)
    test_scores.to_csv(
        test_dir / "test_screening_scores.csv",
        index=False,
        encoding="utf-8-sig",
    )
    expert_summary = (
        test_scores.groupby("expert", sort=True)
        .agg(
            total_cycles=("cycle_id", "size"),
            accepted_cycles=("accepted", "sum"),
            mean_log_likelihood=(
                "quality_log_likelihood",
                "mean",
            ),
            minimum_log_likelihood=(
                "quality_log_likelihood",
                "min",
            ),
            maximum_log_likelihood=(
                "quality_log_likelihood",
                "max",
            ),
        )
        .reset_index()
    )
    expert_summary["rejected_cycles"] = (
        expert_summary["total_cycles"]
        - expert_summary["accepted_cycles"]
    )
    expert_summary["acceptance_rate"] = (
        expert_summary["accepted_cycles"]
        / expert_summary["total_cycles"]
    )
    expert_summary.to_csv(
        test_dir / "test_expert_summary.csv",
        index=False,
        encoding="utf-8-sig",
    )
    accepted_hashes = set(
        test_scores.loc[test_scores["accepted"], "sha256"]
    )
    accepted_records = [
        item
        for item in test_records
        if item.sha256 in accepted_hashes
    ]
    accepted_manifest = manifest_frame(accepted_records)
    accepted_manifest.to_csv(
        test_dir / "accepted_test_cycles.csv",
        index=False,
        encoding="utf-8-sig",
    )
    result = hierarchical_promp(
        accepted_records,
        shrinkage=float(
            promp_cfg.get("covariance_shrinkage", 0.15)
        ),
        regularization=float(
            promp_cfg.get(
                "covariance_regularization", 1e-6
            )
        ),
        confidence_level=float(
            promp_cfg.get("confidence_level", 0.95)
        ),
        predictive_samples=int(
            promp_cfg.get("predictive_samples", 3000)
        ),
        random_state=int(
            promp_cfg.get("random_state", 42)
        ),
    )
    promp_dir = output_root / "04_hierarchical_promp"
    save_promp(
        result, accepted_records, settings, promp_dir
    )
    dpi = int(config["plot"].get("dpi", 220))
    plot_split_overview(
        split_records,
        technique_name,
        output_root / "dataset_split_overview.png",
        dpi,
    )
    plot_prior_reconstruction(
        prior_records,
        settings,
        technique_name,
        prior_dir / "prior_representation_reconstruction.png",
        dpi,
    )
    plot_calibration(
        prior_scores_table[
            "quality_log_likelihood"
        ].to_numpy(dtype=float),
        calibration_scores,
        threshold,
        technique_name,
        calibration_dir / "calibration_threshold.png",
        dpi,
    )
    plot_test_screening(
        test_records,
        test_scores,
        threshold,
        technique_name,
        test_dir / "test_screening.png",
        dpi,
    )
    plot_embedding(
        all_records,
        test_scores,
        settings,
        test_dir / "trajectory_weight_embedding.png",
        dpi,
    )
    plot_promp(
        accepted_records,
        result,
        technique_name,
        promp_dir / "hierarchical_promp_distribution.png",
        dpi,
    )
    plot_promp_samples(
        result,
        settings,
        sample_count=int(
            promp_cfg.get("generated_samples", 30)
        ),
        random_state=int(
            promp_cfg.get("random_state", 42)
        ),
        technique_name=technique_name,
        output_path=promp_dir / "promp_generated_samples.png",
        dpi=dpi,
    )
    plot_full_cycle_components(
        accepted_records,
        result,
        technique_name,
        promp_dir / "full_cycle_promp_components.png",
        dpi,
    )
    run_summary = {
        "technique": str(project["technique_code"]),
        "prior_cycles": len(prior_records),
        "calibration_cycles": len(calibration_records),
        "test_cycles": len(test_records),
        "accepted_test_cycles": len(accepted_records),
        "rejected_test_cycles": (
            len(test_records) - len(accepted_records)
        ),
        "test_acceptance_rate": (
            len(accepted_records) / len(test_records)
        ),
        "experts_in_accepted_test": len(
            {item.expert for item in accepted_records}
        ),
        "representation_mode": settings.mode,
        "resample_points": settings.resample_points,
        "trajectory_weight_dimension": settings.dimension,
        "student_t_components": len(model.mixing_weights),
        "calibrated_log_likelihood_threshold": threshold,
        "cross_split_duplicate_trajectories": int(
            duplicates["sha256"].nunique()
            if not duplicates.empty
            else 0
        ),
        "duplicates_excluded": exclude_duplicates,
        "strict_independent_test": (
            duplicates.empty or exclude_duplicates
        ),
        "population_mean_weighting": str(
            promp_cfg.get("population_mean_weighting", "cycle")
        ),
        "promp_model_kind": result["model_kind"],
        "predictive_samples": result["predictive_samples"],
        "phase_decomposition": False,
        "physical_constraints": {
            "bounded_unit_amplitude": True,
            "zero_cycle_endpoints": True,
            "peak_normalization": True,
            "monotonic_phases": False,
        },
    }
    (output_root / "run_summary.json").write_text(
        json.dumps(run_summary, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(
        f"完成：{technique_name}｜先验{len(prior_records)}｜"
        f"校准{len(calibration_records)}｜测试{len(test_records)}"
    )
    print(
        f"Student-t混合分量={len(model.mixing_weights)}；"
        f"{settings.label}维度={settings.dimension}；"
        f"校准阈值={threshold:.6f}"
    )
    print(
        f"测试通过={len(accepted_records)}；"
        f"拒绝={len(test_records)-len(accepted_records)}；"
        f"参与分层ProMP专家="
        f"{len({item.expert for item in accepted_records})}"
    )
    if not duplicates.empty and not exclude_duplicates:
        print(
            "警告：存在跨集合重复轨迹，按用户要求未剔除；"
            "本次测试结果不是严格独立测试性能。"
        )
    print(f"输出目录：{output_root}")


def main() -> int:
    args = parse_args()
    try:
        run(args.config)
    except Exception as error:
        print(f"错误：{error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
