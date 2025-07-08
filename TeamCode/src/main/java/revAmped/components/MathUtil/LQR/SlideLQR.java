package revAmped.components.MathUtil.LQR;

import com.pedropathing.localization.Matrix;

public class SlideLQR {
    // Continuous-time system (pos, vel, acc)
    private final Matrix A_cont = new Matrix(new double[][]{
            {0, 1, 0},
            {0, 0, 1},
            {0, 0, 0}
    });
    private final Matrix B_cont = new Matrix(new double[][]{
            {0}, {0}, {1}
    });
    private final double dt = 0.01; // 10 ms loop

    // Discrete-time system (using Taylor series)
    private final Matrix A;
    private final Matrix B;

    // LQR weight matrices (Bryson's rule: from max error tolerances)
    private final Matrix Q;
    private final Matrix R;

    // LQR gain (1x3)
    private Matrix K;

    public SlideLQR(double posTol, double velTol, double accTol, double RMult) {
        // Build identity matrix
        Matrix I = new Matrix(new double[][]{{1,0,0},{0,1,0},{0,0,1}});
        // Compute A_d = I + A*dt + 0.5*A^2*dt^2
        Matrix A_dt = new Matrix(A_cont);
        A_dt.multiply(dt);
        Matrix A2 = Matrix.multiply(A_cont, A_cont);
        A2.multiply(0.5 * dt * dt);
        A = new Matrix(I);
        A.plus(A_dt);
        A.plus(A2);
        // Compute B_d = [dt^3/6; dt^2/2; dt]
        B = new Matrix(new double[][]{
                {dt*dt*dt/6.0},
                {dt*dt/2.0},
                {dt}
        });

        // Define max tolerances (example values)
        double uMax   = 1.0;    // input range [-1,1]
        Q = new Matrix(new double[][]{
                {1.0/(posTol*posTol),           0,                0},
                {          0,       1.0/(velTol*velTol),         0},
                {          0,                0,      1.0/(accTol*accTol)}
        });
        R = new Matrix(new double[][]{{RMult/(uMax*uMax)}});

        // Solve discrete Riccati (iterative approach)
        Matrix P = new Matrix(Q);  // initial guess
        for (int it = 0; it < 200; it++) {
            // term1 = A^T * P * A
            Matrix A_t = new Matrix(3,3);
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    A_t.set(i, j, A.get(j, i));
                }
            }
            Matrix AP = Matrix.multiply(A_t, P);
            Matrix term1 = Matrix.multiply(AP, A);

            // Compute Beta = R + B^T * P * B (scalar)
            Matrix PB = Matrix.multiply(P, B); // 3x1
            double beta = R.get(0,0) + B.get(0,0)*PB.get(0,0)
                    + B.get(1,0)*PB.get(1,0)
                    + B.get(2,0)*PB.get(2,0);
            double betaInv = 1.0 / beta;

            // Compute outer product for term2 = A^T*P*B * (B^T*P*A) * betaInv
            Matrix AT_PB = Matrix.multiply(A_t, PB); // 3x1
            Matrix PA = Matrix.multiply(P, A);       // 3x3
            double[] BTPA = new double[3];
            for (int j = 0; j < 3; j++) {
                // B^T * (P*A) for each column j
                BTPA[j] = B.get(0,0)*PA.get(0,j)
                        + B.get(1,0)*PA.get(1,j)
                        + B.get(2,0)*PA.get(2,j);
            }
            Matrix term2 = new Matrix(3,3);
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    double val = AT_PB.get(i,0) * BTPA[j] * betaInv;
                    term2.set(i, j, val);
                }
            }

            // P_next = term1 - term2 + Q
            term1.minus(term2);
            term1.plus(Q);

            // Check convergence (optional)
            // If difference is small, we could break
            P = term1;
        }

        // Compute final gain K = (R + B^T*P*B)^-1 * (B^T * P * A)
        Matrix P_A = Matrix.multiply(P, A); // 3x3
        double[] BTPA = new double[3];
        for (int j = 0; j < 3; j++) {
            BTPA[j] = B.get(0,0)*P_A.get(0,j)
                    + B.get(1,0)*P_A.get(1,j)
                    + B.get(2,0)*P_A.get(2,j);
        }
        // Recompute Beta with final P
        double beta = R.get(0,0) + B.get(0,0)* (P.get(0,2)*B.get(0,0) + P.get(1,2)*B.get(1,0) + P.get(2,2)*B.get(2,0))
                + B.get(1,0)* (P.get(0,2)*B.get(1,0) + P.get(1,2)*B.get(1,0) + P.get(2,2)*B.get(1,0))
                + B.get(2,0)* (P.get(0,2)*B.get(2,0) + P.get(1,2)*B.get(2,0) + P.get(2,2)*B.get(2,0));
        // (Because B has zeros except last, this simplifies to R+P(3,3)*B(3,1)^2 but we compute generally)
        double betaInv = 1.0 / beta;
        // Form K matrix (1x3)
        K = new Matrix(1, 3);
        for (int j = 0; j < 3; j++) {
            K.set(0, j, BTPA[j] * betaInv);
        }
    }

    /**
     * Given the 3×1 state error (position, velocity, acceleration),
     * returns the scalar power command u in [-1,1].
     */
    public double getControl(Matrix error) {
        // Compute u = K * error
        Matrix uMat = Matrix.multiply(K, error); // result is 1x1
        double u = uMat.get(0, 0);
        // Clamp to [-1, 1]
        if (u > 1.0)  u = 1.0;
        if (u < -1.0) u = -1.0;
        return u;
    }
}