#pragma once
#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>
#include <string>

namespace humanoid_native {
struct DiscreteLQRResult {
    Eigen::MatrixXd gains;
    double relativeResidual = 0.0;
    int iterations = 0;
};

// Structured doubling for P = Q + A' P A - A' P B (R+B' P B)^-1 B' P A.
// No hardcoded gains, external process, Python, or BLAS runtime.
inline DiscreteLQRResult solveDiscreteLQR(const Eigen::MatrixXd& A,
                                          const Eigen::MatrixXd& B,
                                          const Eigen::MatrixXd& Q,
                                          const Eigen::MatrixXd& R) {
    const int n=A.rows();
    if(n<=0 || A.cols()!=n || B.rows()!=n || Q.rows()!=n || Q.cols()!=n ||
       R.rows()!=B.cols() || R.cols()!=B.cols() || !A.allFinite() ||
       !B.allFinite() || !Q.allFinite() || !R.allFinite())
        throw std::invalid_argument("Invalid discrete LQR matrices");
    const Eigen::MatrixXd I=Eigen::MatrixXd::Identity(n,n);
    Eigen::LDLT<Eigen::MatrixXd> rLDLT(R);
    if(rLDLT.info()!=Eigen::Success || (rLDLT.vectorD().array()<=0).any())
        throw std::runtime_error("LQR control penalty R must be positive definite");
    Eigen::MatrixXd Ak=A;
    Eigen::MatrixXd G=B*rLDLT.solve(B.transpose());
    Eigen::MatrixXd H=Q;
    int iterations=0;
    for(int i=0;i<45;++i) {
        const Eigen::MatrixXd F=I+G*H;
        Eigen::PartialPivLU<Eigen::MatrixXd> lu(F);
        const Eigen::MatrixXd V=lu.solve(Ak);
        const Eigen::MatrixXd Hnext=(H+Ak.transpose()*H*V).eval();
        const Eigen::MatrixXd Gnext=(G+Ak*lu.solve(G)*Ak.transpose()).eval();
        const Eigen::MatrixXd Anext=(Ak*V).eval();
        const double relativeChange=(Hnext-H).norm()/(1.0+Hnext.norm());
        Ak=Anext;
        G=.5*(Gnext+Gnext.transpose());
        H=.5*(Hnext+Hnext.transpose());
        iterations=i+1;
        if(!H.allFinite() || !G.allFinite() || !Ak.allFinite())
            throw std::runtime_error("Discrete LQR structured doubling diverged");
        if(relativeChange<1e-11 && Ak.norm()<1e-7) break;
    }
    const Eigen::MatrixXd S=R+B.transpose()*H*B;
    Eigen::LDLT<Eigen::MatrixXd> sLDLT(S);
    if(sLDLT.info()!=Eigen::Success || (sLDLT.vectorD().array()<=0).any())
        throw std::runtime_error("Discrete LQR feedback matrix is not positive definite");
    const Eigen::MatrixXd K=sLDLT.solve(B.transpose()*H*A);
    const Eigen::MatrixXd residualMatrix=H-(Q+A.transpose()*H*A-A.transpose()*H*B*K);
    const double residual=residualMatrix.norm()/(1.0+H.norm());
    if(!K.allFinite() || !std::isfinite(residual) || residual>1e-5)
        throw std::runtime_error("Discrete LQR Riccati residual too large: "+std::to_string(residual));
    return {K,residual,iterations};
}
} // namespace humanoid_native
