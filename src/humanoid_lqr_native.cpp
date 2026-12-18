// Native C++ computation of stance candidate, inverse-dynamics feedforward,
// MuJoCo discrete linearization and discrete-time LQR gain. No Python data.
#include "humanoid_lqr_native.h"
#include "discrete_lqr.h"
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace humanoid_native {
namespace {
using Matrix = Eigen::MatrixXd;
using Vector = Eigen::VectorXd;
using RowMajorMatrix = Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
struct DataDel {void operator()(mjData* data) const {if(data) mj_deleteData(data);}};
int requiredId(const mjModel* model, mjtObj type, const char* name) {
    const int id=mj_name2id(model,type,name);
    if(id<0) throw std::runtime_error(std::string("Missing MuJoCo object: ")+name);
    return id;
}

struct FootSupport {int left=0,right=0; double fleft=0,fright=0;};
FootSupport footSupport(const mjModel* m, const mjData* d) {
    FootSupport out;
    mjtNum wrench[6]{};
    for(int i=0;i<d->ncon;++i) {
        const auto& contact=d->contact[i];
        const int b1=m->geom_bodyid[contact.geom1],b2=m->geom_bodyid[contact.geom2];
        if((b1==0)==(b2==0)) continue;
        const int foot=(b1==0?contact.geom2:contact.geom1);
        const char* name=mj_id2name(m,mjOBJ_GEOM,foot);
        if(!name) continue;
        const std::string n(name);
        const bool left=n.starts_with("foot1_left") || n.starts_with("foot2_left");
        const bool right=n.starts_with("foot1_right") || n.starts_with("foot2_right");
        if(!left && !right) continue;
        mj_contactForce(m,d,i,wrench);
        if(wrench[0]>1.0) {
            if(left) {++out.left;out.fleft+=wrench[0];}
            else {++out.right;out.fright+=wrench[0];}
        }
    }
    return out;
}

std::vector<double> pose(const mjModel* m,int kind,double height) {
    std::vector<double> q(m->qpos0,m->qpos0+m->nq);
    q[0]=q[1]=0.0;q[2]=height;
    q[3]=1.0; q[4]=q[5]=q[6]=0.0;
    // Pose values match the original experimental two-foot search.
    for(int j=0;j<m->njnt;++j) {
        if(m->jnt_type[j]==mjJNT_FREE) continue;
        q[m->jnt_qposadr[j]]=0.0;
    }
    if(kind!=0) {
        const double hip=kind==1 ? -.12 : -.30;
        const double knee=kind==1 ? -.27 : -.55;
        const double ankle=kind==1 ? -.15 : -.25;
        for(const char* side : {"left","right"}) {
            for(const auto& [part,value]: {std::pair{"hip_y_",hip},std::pair{"knee_",knee},std::pair{"ankle_y_",ankle}}) {
                const std::string name=std::string(part)+side;
                const int joint=requiredId(m,mjOBJ_JOINT,name.c_str());
                q[m->jnt_qposadr[joint]]=value;
            }
        }
    }
    return q;
}

Matrix motorMap(const mjModel* m) {
    // This model has only direct joint motors. Do not assume a dense
    // data->actuator_moment array (MuJoCo 4 uses sparse storage).
    Matrix map=Matrix::Zero(m->nv,m->nu);
    for(int a=0;a<m->nu;++a) {
        if(m->actuator_trntype[a]!=mjTRN_JOINT)
            throw std::runtime_error("Native inverse-force fit requires direct-joint motors");
        const int joint=m->actuator_trnid[2*a];
        if(joint<0 || m->jnt_type[joint]!=mjJNT_HINGE)
            throw std::runtime_error("Native inverse-force fit requires 1-DOF hinge joints");
        map(m->jnt_dofadr[joint],a)=m->actuator_gear[6*a];
    }
    if(Eigen::FullPivLU<Matrix>(map).rank()!=m->nu)
        throw std::runtime_error("Actuator moment map is not full column rank");
    return map;
}

struct Candidate {
    std::vector<double> q;
    Vector u;
    double score=std::numeric_limits<double>::infinity(),rootAccel=0,jointAccel=0;
    FootSupport feet;
    bool valid=false;
};
Candidate evaluate(const mjModel* m,mjData* d,const std::vector<double>& q,const Matrix& motors) {
    mj_resetData(m,d);
    std::copy(q.begin(),q.end(),d->qpos);
    std::fill(d->qvel,d->qvel+m->nv,0.0);
    std::fill(d->ctrl,d->ctrl+m->nu,0.0);
    mj_forward(m,d);
    auto feet=footSupport(m,d);
    if(feet.left<2 || feet.right<2 || feet.fleft<10.0 || feet.fright<10.0) return {};
    std::fill(d->qacc,d->qacc+m->nv,0.0);
    mj_inverse(m,d);
    Vector generalForce=Eigen::Map<const Vector>(d->qfrc_inverse,m->nv);
    const Vector u=motors.colPivHouseholderQr().solve(generalForce);
    if(!u.allFinite()) return {};
    for(int a=0;a<m->nu;++a) {
        if(m->actuator_ctrllimited[a] &&
           (u[a]<m->actuator_ctrlrange[2*a] || u[a]>m->actuator_ctrlrange[2*a+1])) return {};
    }
    std::copy(u.data(),u.data()+m->nu,d->ctrl);
    mj_forward(m,d);
    feet=footSupport(m,d);
    if(feet.left<2 || feet.right<2) return {};
    const double rootAccel=Eigen::Map<const Vector>(d->qacc,6).norm();
    const double jointAccel=std::sqrt(Eigen::Map<const Vector>(d->qacc+6,m->nv-6).squaredNorm()/(m->nv-6));
    const double residual=(generalForce-motors*u).norm();
    double mass=0;for(int b=0;b<m->nbody;++b) mass+=m->body_mass[b];
    const double weight=mass*std::sqrt(m->opt.gravity[0]*m->opt.gravity[0]+m->opt.gravity[1]*m->opt.gravity[1]+m->opt.gravity[2]*m->opt.gravity[2]);
    const double forceError=std::abs(feet.fleft+feet.fright-weight)/std::max(weight,1e-6);
    Candidate c;
    c.q=q;c.u=u;c.rootAccel=rootAccel;c.jointAccel=jointAccel;c.feet=feet;
    c.score=5*rootAccel+jointAccel+.05*residual+10*forceError;c.valid=true;
    return c;
}

Matrix costMatrix(const mjModel* m,mjData* d) {
    const int nv=m->nv;
    const int torso=requiredId(m,mjOBJ_BODY,"torso");
    const int left=requiredId(m,mjOBJ_BODY,"foot_left");
    const int right=requiredId(m,mjOBJ_BODY,"foot_right");
    std::vector<mjtNum> jcom(3*nv), jl(3*nv),jr(3*nv);
    mj_jacSubtreeCom(m,d,jcom.data(),torso);
    mj_jacBodyCom(m,d,jl.data(),nullptr,left);
    mj_jacBodyCom(m,d,jr.data(),nullptr,right);
    Eigen::Map<const RowMajorMatrix> Jcom(jcom.data(),3,nv),Jl(jl.data(),3,nv),Jr(jr.data(),3,nv);
    Matrix support=(Jcom.topRows(2)-.5*(Jl.topRows(2)+Jr.topRows(2))).eval();
    Matrix pos=900.0*support.transpose()*support;
    for(int j=0;j<m->njnt;++j) {
        if(m->jnt_type[j]==mjJNT_FREE) continue;
        const char* name=mj_id2name(m,mjOBJ_JOINT,j);
        const std::string nm=name ? name : "";
        const bool legOrTorso = nm.find("abdomen")!=std::string::npos || nm.find("hip")!=std::string::npos ||
            nm.find("knee")!=std::string::npos || nm.find("ankle")!=std::string::npos;
        pos(m->jnt_dofadr[j],m->jnt_dofadr[j])+=legOrTorso ? 3.0 : .3;
    }
    pos.block(3,3,3,3).diagonal().array()+=25.0;
    Matrix Q=Matrix::Zero(2*nv,2*nv);
    Q.topLeftCorner(nv,nv)=pos+1e-7*Matrix::Identity(nv,nv);
    Q.bottomRightCorner(nv,nv)=.8*Matrix::Identity(nv,nv);
    return Q;
}

} // namespace

ComputedController compute(const mjModel* m) {
    if(!m || m->nq!=28 || m->nv!=27 || m->nu!=21)
        throw std::runtime_error("Native LQR requires original MuJoCo humanoid (nq=28 nv=27 nu=21)");
    std::unique_ptr<mjData,DataDel> d(mj_makeData(m));
    if(!d) throw std::runtime_error("Cannot allocate MuJoCo data");
    const Matrix motors=motorMap(m);
    Candidate best;
    const char* names[]={"straight","soft_knees","bent_knees"};
    std::cout<<"C++ native reference search: original root height="<<m->qpos0[2]<<" m\n";
    for(int kind=0;kind<3;++kind) {
        Candidate bestKind;
        for(int k=0;k<=90;++k) {
            const double delta=-.045+(.09/90.0)*k;
            Candidate c=evaluate(m,d.get(),pose(m,kind,m->qpos0[2]+delta),motors);
            if(c.valid && c.score<bestKind.score) bestKind=std::move(c);
        }
        if(bestKind.valid) {
            std::cout<<names[kind]<<" score="<<bestKind.score<<" root_acc="<<bestKind.rootAccel
                     <<" joint_acc="<<bestKind.jointAccel<<" contacts="<<bestKind.feet.left
                     <<"/"<<bestKind.feet.right<<'\n';
            if(bestKind.score<best.score) best=std::move(bestKind);
        } else std::cout<<names[kind]<<" unsupported or exceeds control limits\n";
    }
    if(!best.valid) throw std::runtime_error("No contact-supported motor-feasible two-foot pose found");
    mj_resetData(m,d.get());
    std::copy(best.q.begin(),best.q.end(),d->qpos);
    std::copy(best.u.data(),best.u.data()+m->nu,d->ctrl);
    mj_forward(m,d.get());
    const Matrix Q=costMatrix(m,d.get());
    const Matrix R=Matrix::Identity(m->nu,m->nu);
    const int n=2*m->nv;
    std::vector<mjtNum> ab(std::size_t(n)*n),bb(std::size_t(n)*m->nu);
    mjd_transitionFD(m,d.get(),1e-6,1,ab.data(),bb.data(),nullptr,nullptr);
    const Matrix A=Eigen::Map<const RowMajorMatrix>(ab.data(),n,n);
    const Matrix B=Eigen::Map<const RowMajorMatrix>(bb.data(),n,m->nu);
    if(!A.allFinite() || !B.allFinite()) throw std::runtime_error("Non-finite MuJoCo linearized dynamics");
    std::cout<<"C++ native discrete LQR solve: "<<n<<" states, "<<m->nu<<" controls\n";
    const auto result=solveDiscreteLQR(A,B,Q,R);
    std::cout<<"DARE iterations="<<result.iterations<<" relative residual="<<result.relativeResidual<<'\n';
    ComputedController out;
    out.qref=best.q;out.uref.assign(best.u.data(),best.u.data()+m->nu);
    out.gains.reserve(std::size_t(n)*m->nu);
    for(int i=0;i<m->nu;++i) for(int j=0;j<n;++j) out.gains.push_back(result.gains(i,j));
    out.candidateScore=best.score;out.rootAccel=best.rootAccel;out.jointAccel=best.jointAccel;
    out.riccatiResidual=result.relativeResidual;out.riccatiIterations=result.iterations;
    std::cout<<"C++ generated gain matrix: "<<m->nu<<" x "<<n<<" (no precomputed CSV)\n";
    std::cout<<"Static equilibrium screen: "<<((best.rootAccel<.15 && best.jointAccel<.6)?"PASS":"FAIL")<<" (separate from rollout)\n";
    return out;
}
} // namespace humanoid_native
