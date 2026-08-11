#include "cusopr.h"

cusmat cusopr::GetRow(cusmat *m, int row)
{
    cusmat t(1, m->cols());
    for (int i = 0; i < m->cols(); ++i)
        t.insert(0, i, m->extract(row, i));
    return t;
}

cusmat cusopr::GetCol(cusmat *m, int col)
{
    cusmat t(m->rows(), 1);
    for (int i = 0; i < m->rows(); ++i)
        t.insert(i, 0, m->extract(i, col));
    return t;
}

void cusopr::MultiplyMatrix(cusmat *m1, cusmat *m2, cusmat *m12)
{
    double value;
    m12->resize(m1->rows(), m2->cols());
    if (m1->cols() != m2->rows()) return;
    for (int i = 0; i < m1->rows(); ++i)
    {
        for (int j = 0; j < m2->cols(); ++j)
        {
            value = 0;
            for (int k = 0; k < m1->cols(); ++k)
                value += m1->extract(i, k) * m2->extract(k, j);
            m12->insert(i, j, value);
        }
    }
}

void cusopr::AddMatrix(cusmat *m1, cusmat *m2, cusmat *m12)
{
    m12->resize(m1->rows(), m1->cols());
    if (m1->cols() != m2->cols()
            || m1->rows() != m2->rows()) return;
    for (int i = 0; i < m1->rows(); ++i)
        for (int j = 0; j < m1->cols(); ++j)
            m12->insert(i, j, m1->extract(i, j) + m2->extract(i, j));
}

void cusopr::MinusMatrix(cusmat *m1, cusmat *m2, cusmat *m12)
{
    m12->resize(m1->rows(), m1->cols());
    if (m1->cols() != m2->cols()
            || m1->rows() != m2->rows()) return;
    for (int i = 0; i < m1->rows(); ++i)
        for (int j = 0; j < m1->cols(); ++j)
            m12->insert(i, j, m1->extract(i, j) - m2->extract(i, j));
}

void cusopr::TransportMatrix(cusmat *m1, cusmat *m2)
{
    m2->resize(m1->rows(), m1->cols());
    if (m1->cols() != m1->rows()
            || !m1->cols()) return;
    for (int i = 0; i < m1->rows(); ++i)
        for (int j = 0; j < m1->cols(); ++j)
            m2->insert(i, j, m1->extract(j, i));
}

void cusopr::InvertMatrix(cusmat *m1, cusmat *m2)
{
    if (m1->cols() != m1->rows() || !m1->cols()) return;
    int dims = m1->rows();
    double **tmp;
    tmp = new double*[dims];
    for (int i = 0; i < dims; ++i)
    {
        tmp[i] = new double[dims];
        for (int j = 0; j < dims; ++j)
            tmp[i][j] = m1->extract(i, j);
    }

    double d, p;
    int *is = new int[dims];
    int *js = new int[dims];
    for (int k = 0; k < dims; ++k)
    {
        d = 0.0;
        for (int i = k; i < dims; ++i)
        {
            for (int j = k; j < dims; ++j)
            {
                p = abs(tmp[i][j]);
                if (p > d)
                {
                    d = p;
                    is[k] = i;
                    js[k] = j;
                }
            }
        }
        if (!d)
        {
            m2->full(0);
            for (int i = 0; i < dims; ++i)
                delete [] tmp[i];
            delete [] tmp;
            delete [] is, js;
            return;
        }
        if (is[k] != k)
        {
            for (int i = 0; i < dims; ++i)
            {
                p = tmp[k][i];
                tmp[k][i] = tmp[is[k]][i];
                tmp[is[k]][i] = p;
            }
        }
        if (js[k] != k)
        {
            for (int i = 0; i < dims; ++i)
            {
                p = tmp[i][k];
                tmp[i][k] = tmp[i][js[k]];
                tmp[i][js[k]] = p;
            }
        }
        tmp[k][k] = 1.0 / tmp[k][k];
        for (int i = 0; i < dims; ++i)
            tmp[k][i] = (i!=k) ? tmp[k][i]*tmp[k][k] : tmp[k][i];
        for (int i = 0; i < dims; ++i)
        {
            if (i == k) continue;
            for (int j = 0; j < dims; ++j)
                tmp[i][j] = (j!=k) ? tmp[i][j]-tmp[i][k]*tmp[k][j] : tmp[i][j];
        }
        for (int i = 0; i < dims; ++i)
            tmp[i][k] = (i!=k) ? -tmp[i][k]*tmp[k][k] : tmp[i][k];
    }
    for (int k = dims-1; k >= 0; --k)
    {
        if (js[k] != k)
        {
            for (int i = 0; i < dims; ++i)
            {
                p = tmp[k][i];
                tmp[k][i] = tmp[js[k]][i];
                tmp[js[k]][i] = p;
            }
        }
        if (is[k] != k)
        {
            for (int i = 0; i < dims; ++i)
            {
                p = tmp[i][k];
                tmp[i][k] = tmp[i][is[k]];
                tmp[i][is[k]] = p;
            }
        }
    }

    for (int i = 0; i < dims; ++i)
    {
        for (int j = 0; j < dims; ++j)
            m2->insert(i, j, tmp[i][j]);
        delete [] tmp[i];
    }
    delete [] is, js;
    delete [] tmp;
}

void cusopr::CopyMatrix(cusmat *m1, cusmat *m2)
{
    m2->resize(m1->rows(), m1->cols());
    for (int i = 0; i < m1->rows(); ++i)
        for (int j = 0; j < m1->cols(); ++j)
            m2->insert(i, j, m1->extract(i, j));
}
