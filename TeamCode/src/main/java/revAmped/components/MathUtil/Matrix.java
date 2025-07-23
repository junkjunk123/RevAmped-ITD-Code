//
// Source code recreated from a .class file by IntelliJ IDEA
// (powered by FernFlower decompiler)
//

package revAmped.components.MathUtil;

import java.util.Arrays;
import java.util.Locale;
import org.jetbrains.annotations.NotNull;

public class Matrix {
    private double[][] matrix;
    private int rowCount;
    private int colCount;

    public Matrix() {
        this(0, 0);
    }

    public Matrix(int rowCount, int colCount) {
        this.rowCount = rowCount;
        this.colCount = colCount;
        this.matrix = new double[this.rowCount][this.colCount];
    }

    public Matrix(double[][] m) {
        this.setMatrix(m);
    }

    public void setMatrix(Matrix setMatrix) {
        this.setMatrix(setMatrix.getMatrix());
    }

    public void setMatrix(double[][] setMatrix) {
        int columns = setMatrix[0].length;

        for (double[] doubles : setMatrix) {
            if (doubles.length != columns) {
                return;
            }
        }

        this.matrix = deepCopy(setMatrix);
        this.rowCount = setMatrix.length;
        this.colCount = setMatrix[0].length;
    }

    public Matrix copy() {
        Matrix output = new Matrix(this.rowCount, this.colCount);

        for(int i = 0; i < this.rowCount; ++i) {
            double[] temp = new double[this.colCount];
            temp = Arrays.copyOf(this.getRow(i), this.colCount);
            output.setRow(i, temp);
        }

        return output;
    }

    public static double[][] deepCopy(double[][] copyMatrix) {
        double[][] returnMatrix = new double[copyMatrix.length][copyMatrix[0].length];

        for(int i = 0; i < copyMatrix.length; ++i) {
            returnMatrix[i] = Arrays.copyOf(copyMatrix[i], copyMatrix[i].length);
        }

        return returnMatrix;
    }

    public double[][] getMatrix() {
        return this.matrix;
    }

    public int getRows() {
        return this.rowCount;
    }

    public int getColumns() {
        return this.colCount;
    }

    public int[] getSize() {
        return new int[]{this.rowCount, this.colCount};
    }

    public double[] get(int row) {
        return Arrays.copyOf(this.matrix[row], this.matrix[row].length);
    }

    public boolean set(int row, double[] input) {
        if (input.length != this.getColumns()) {
            return false;
        } else {
            this.matrix[row] = Arrays.copyOf(input, input.length);
            return true;
        }
    }

    public double[] getRow(int row) {
        return Arrays.copyOf(this.matrix[row], this.colCount);
    }

    public void setRow(int row, double... elements) {
        int len = Math.min(elements.length, this.rowCount);

        for(int i = 0; i < len; ++i) {
            this.matrix[row][i] = elements[i];
        }

    }

    public double[] getCol(int col) {
        double[] output = new double[this.rowCount];

        for(int i = 0; i < this.rowCount; ++i) {
            output[i] = this.matrix[i][col];
        }

        return output;
    }

    public void setCol(int col, double... elements) {
        int len = Math.min(elements.length, this.rowCount);

        for(int i = 0; i < len; ++i) {
            this.matrix[i][col] = elements[i];
        }

    }

    public double get(int row, int col) {
        return this.matrix[row][col];
    }

    public void set(int row, int col, double value) {
        this.matrix[row][col] = value;
    }

    public Matrix plus(Matrix other) {
        if (other.rowCount == this.rowCount && other.colCount == this.colCount) {
            Matrix output = new Matrix(this.rowCount, this.colCount);
            double[] nRow = new double[output.colCount];

            for(int i = 0; i < output.rowCount; ++i) {
                for(int j = 0; j < nRow.length; ++j) {
                    nRow[j] = this.matrix[i][j] + other.matrix[i][j];
                }

                output.setRow(i, nRow);
            }

            return output;
        } else {
            throw new RuntimeException(String.format("Size is not equal. size(A) = [%d, %d]; size(B) = [%d, %d]", this.rowCount, this.colCount, other.rowCount, other.colCount));
        }
    }

    public Matrix minus(Matrix other) {
        if (other.rowCount == this.rowCount && other.colCount == this.colCount) {
            Matrix output = new Matrix(this.rowCount, this.colCount);
            double[] nRow = new double[output.colCount];

            for(int i = 0; i < output.rowCount; ++i) {
                for(int j = 0; j < nRow.length; ++j) {
                    nRow[j] = this.matrix[i][j] - other.matrix[i][j];
                }

                output.setRow(i, nRow);
            }

            return output;
        } else {
            throw new RuntimeException(String.format("Size is not equal. size(A) = [%d, %d]; size(B) = [%d, %d]", this.rowCount, this.colCount, other.rowCount, other.colCount));
        }
    }

    public Matrix multiply(double scalar) {
        Matrix output = new Matrix(this.rowCount, this.colCount);

        for(int i = 0; i < output.rowCount; ++i) {
            for(int j = 0; j < output.colCount; ++j) {
                output.matrix[i][j] = scalar * this.matrix[i][j];
            }
        }

        return output;
    }

    public Matrix multiply(Matrix other) {
        if (other.rowCount != this.colCount) {
            throw new RuntimeException(String.format("Size mismatch for matrix multiplication. size(A) = [%d, %d]; size(B) = [%d, %d]", this.rowCount, this.colCount, other.rowCount, other.colCount));
        } else {
            Matrix output = new Matrix(this.rowCount, other.colCount);

            for(int i = 0; i < output.rowCount; ++i) {
                double[] rowSample = this.getRow(i);

                for(int j = 0; j < output.colCount; ++j) {
                    double dpSum = 0.0;
                    double[] colSample = other.getCol(j);

                    for(int k = 0; k < rowSample.length; ++k) {
                        dpSum += rowSample[k] * colSample[k];
                    }

                    output.matrix[i][j] = dpSum;
                }
            }

            return output;
        }
    }

    public static Matrix multiply(Matrix one, Matrix two) {
        return one.multiply(two);
    }

    public Matrix unaryMinus() {
        return this.multiply(-1.0);
    }

    public Matrix transposed() {
        Matrix output = new Matrix(this.colCount, this.rowCount);

        for(int i = 0; i < this.colCount; ++i) {
            output.setRow(i, this.getCol(i));
        }

        return output;
    }

    public void rowSwap(int srcRow, int destRow) {
        double[] cachedRow = Arrays.copyOf(this.matrix[srcRow], this.colCount);
        this.matrix[srcRow] = Arrays.copyOf(this.matrix[destRow], this.colCount);
        this.matrix[destRow] = Arrays.copyOf(cachedRow, cachedRow.length);
    }

    public void rowScale(int row, double scalar) {
        for(int i = 0; i < this.colCount; ++i) {
            double[] var10000 = this.matrix[row];
            var10000[i] *= scalar;
        }

    }

    public void rowAdd(int srcRow, int destRow, double scalar) {
        for(int i = 0; i < this.colCount; ++i) {
            double[] var10000 = this.matrix[destRow];
            var10000[i] += this.matrix[srcRow][i] * scalar;
        }

    }

    public static Matrix[] rref(Matrix matrix, Matrix augment) {
        Matrix outputMatrix = matrix.copy();
        Matrix outputAugment = augment.copy();
        int rowLim = outputMatrix.getRows();
        int colLim = outputMatrix.getColumns();
        int currentCol = 0;

        int r1;
        int pivotCol;
        int r2;
        double scalar;
        for(r1 = 0; r1 < rowLim; ++r1) {
            for(pivotCol = 0; pivotCol < colLim; ++pivotCol) {
                r2 = isPivotInCol(outputMatrix, r1, pivotCol);
                if (r2 != -1) {
                    currentCol = pivotCol;
                    outputMatrix.rowSwap(r1, r2);
                    outputAugment.rowSwap(r1, r2);
                    break;
                }
            }

            for(pivotCol = r1 + 1; pivotCol < rowLim; ++pivotCol) {
                if (outputMatrix.get(pivotCol, currentCol) != 0.0) {
                    scalar = -outputMatrix.get(pivotCol, currentCol) / outputMatrix.get(r1, currentCol);
                    outputMatrix.rowAdd(r1, pivotCol, scalar);
                    outputAugment.rowAdd(r1, pivotCol, scalar);
                }
            }
        }

        for(r1 = 0; r1 < rowLim; ++r1) {
            pivotCol = -1;

            for(r2 = 0; r2 < colLim; ++r2) {
                if (outputMatrix.get(r1, r2) != 0.0) {
                    pivotCol = r2;
                    break;
                }
            }

            if (pivotCol != -1) {
                scalar = 1.0 / outputMatrix.get(r1, pivotCol);
                outputMatrix.rowScale(r1, scalar);
                outputAugment.rowScale(r1, scalar);
            }
        }

        for(r1 = colLim - 1; r1 > 0; --r1) {
            pivotCol = -1;

            for(r2 = 0; r2 < colLim; ++r2) {
                if (outputMatrix.get(r1, r2) != 0.0) {
                    pivotCol = r2;
                    break;
                }
            }

            if (pivotCol != -1) {
                for(r2 = 0; r2 < r1; ++r2) {
                    scalar = -outputMatrix.get(r2, pivotCol);
                    outputMatrix.rowAdd(r1, r2, scalar);
                    outputAugment.rowAdd(r1, r2, scalar);
                }
            }
        }

        return new Matrix[]{outputMatrix, outputAugment};
    }

    private static int isPivotInCol(Matrix queriedMatrix, int startRow, int col) {
        int output = -1;

        for(int r1 = startRow; r1 < queriedMatrix.getRows(); ++r1) {
            if (queriedMatrix.get(r1, col) != 0.0) {
                output = r1;
                break;
            }
        }

        return output;
    }

    @NotNull
    public String toString() {
        StringBuilder builder = new StringBuilder("[");

        for(int i = 0; i < this.rowCount; ++i) {
            for(int j = 0; j < this.colCount; ++j) {
                builder.append(String.format(Locale.getDefault(), "%.5f, ", this.matrix[i][j]));
            }

            builder.append("\b\b; ");
        }

        builder.append("\b\b]");
        return builder.toString();
    }
}
