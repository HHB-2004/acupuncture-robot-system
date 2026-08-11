#ifndef cusopr_H
#define cusopr_H

#include <stdio.h>
#include <vector>
#include <iostream>

class cusmat //define matrix itself
{
public:
    cusmat() : mRow(0), mCol(0) {
        elements.resize(0); }
    cusmat(int row, int col) {
        resize(row, col); }
    ~cusmat() {
        elements.clear();
        elements.resize(0); } //release space

    void import(double *src, int length) {
        elements.resize(length);
        for (int i = 0; i < length; ++i)
            elements[i] = src[i];
        mRow = 1; mCol = length; }
    void reshape(int rows, int cols) {
        mRow = rows; mCol = cols;
        elements.resize(rows*cols); }
    void resize(int rows, int cols) {
        mRow = rows; mCol = cols;
        elements.resize(rows*cols);
        full(0); }
    double extract(int row, int col) {
        return elements[mCol*row+col]; }
    void insert(int row, int col, double value) {
        elements[mCol*row+col] = value; }
    void full(double value) {
        for (int i = 0; i < mRow*mCol; ++i)
            elements[i] = value; }
    void scale(double value) {
        for (int i = 0; i < mRow*mCol; ++i)
            elements[i] *= value; }
    double minimum() {
        double temp(elements[0]);
        for (int i = 0; i < mRow*mCol; ++i)
            temp = elements[i] < temp ? elements[i] : temp;
        return temp; }
    double maximum(){
        double temp(elements[0]);
        for (int i = 0; i < mRow*mCol; ++i)
            temp = elements[i] > temp ? elements[i] : temp;
        return temp;

    }
    int rows() { return mRow; }
    int cols() { return mCol; }
    void print() {
        for (int i = 0; i < mRow*mCol; ++i)
        {
            std::cout << elements[i];
            if (i%mCol != mCol-1) std::cout << ", ";
            else std::cout << std::endl;
        }
        std::cout << std::endl; }

private:
    std::vector< double > elements;
    int mRow, mCol;
};

class cusopr //for matrix calculation
{
public:
    static cusmat GetRow(cusmat *m, int row);
    static cusmat GetCol(cusmat *m, int col);
    static void MultiplyMatrix(cusmat *m1, cusmat *m2, cusmat *m12);
    static void AddMatrix(cusmat *m1, cusmat *m2, cusmat *m12);
    static void MinusMatrix(cusmat *m1, cusmat *m2, cusmat *m12);
    static void TransportMatrix(cusmat *m1, cusmat *m2);
    static void InvertMatrix(cusmat *m1, cusmat *m2);
    static void CopyMatrix(cusmat *m1, cusmat *m2);
};

#endif // cusopr_H
