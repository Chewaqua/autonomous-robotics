// C++20 free-root humanoid controller: whole-body LQR with bounded shoulder PD.
// Computes stance, feedforward, MuJoCo linearization and Riccati gains in C++ at startup.
#include "humanoid_lqr_port_core.h"
#include "humanoid_lqr_native.h"
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#ifdef _WIN32
#include "humanoid_win32_viewer.h"
#endif
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
namespace fs = std::filesystem;
using humanoid_lqr_port::armOffset;
using humanoid_lqr_port::control;
using humanoid_lqr_port::shoulderAssist;

struct ContactCounts {int left=0, right=0;};
static ContactCounts countLoadedFeet(const mjModel* m, const mjData* d) {
    ContactCounts result;
    mjtNum wrench[6]{};
    for (int i=0;i<d->ncon;++i) {
        const auto& c=d->contact[i];
        const int b1=m->geom_bodyid[c.geom1], b2=m->geom_bodyid[c.geom2];
        if ((b1==0)==(b2==0)) continue;
        const int footGeom=(b1==0 ? c.geom2 : c.geom1);
        const char* name=mj_id2name(m,mjOBJ_GEOM,footGeom);
        if (!name) continue;
        const bool left=(std::strncmp(name,"foot1_left",10)==0 ||
                         std::strncmp(name,"foot2_left",10)==0);
        const bool right=(std::strncmp(name,"foot1_right",11)==0 ||
                          std::strncmp(name,"foot2_right",11)==0);
        if (!left && !right) continue;
        mj_contactForce(m,d,i,wrench);
        if (wrench[0]>1.0) {if(left) ++result.left; else ++result.right;}
    }
    return result;
}
static const char* phase(double t) {
    if (t<1.) return "stand";
    if (t<2.) return "raise";
    if (t<3.) return "hold";
    if (t<4.) return "return";
    return "rest";
}
struct TrialResults {
    double maxTilt=0, minHeight=1e10, maxHoldError=0, maxHoldMotion=0;
    double peakArmMotion=0, finalError=0;
    int contactLoss=0, clipped=0, pushSteps=0;
    double firstFall=-1;
};
struct ModelDel {void operator()(mjModel* m) const {if(m) mj_deleteModel(m);}};
struct DataDel {void operator()(mjData* d) const {if(d) mj_deleteData(d);}};

static TrialResults runTrial(const mjModel* m,
                             const std::vector<double>& qref,
                             const std::vector<double>& uref,
                             const std::vector<double>& K,
                             const fs::path& file,
                             bool armEnabled, double push,
                             int torso, int shoulderQpos, int shoulderDof,
                             int shoulderActuator, double lever,
                             const std::function<bool(const mjModel*, mjData*)>& display = {}) {
    std::unique_ptr<mjData,DataDel> d(mj_makeData(m));
    if (!d) throw std::runtime_error("mj_makeData failed");
    mj_resetData(m,d.get());
    std::copy(qref.begin(),qref.end(),d->qpos);
    std::copy(uref.begin(),uref.end(),d->ctrl);
    mj_forward(m,d.get());
    const double dt=m->opt.timestep;
    const auto steps=static_cast<int>(std::llround(5.0/dt));
    if (std::abs(steps*dt-5.0)>1e-7) throw std::runtime_error("Expected 5 seconds divisible by model timestep");
    std::ofstream out(file);
    if (!out) throw std::runtime_error("Cannot create: "+file.string());
    out << std::setprecision(17);
    out << "time_s,phase,arm_target_rad,arm_actual_rad,arm_error_rad,root_z_m,torso_tilt_rad,fell,"
           "left_loaded_contacts,right_loaded_contacts,clipped,push_force_N,max_abs_ctrl,root_x_m,root_y_m,root_vx_m_s,root_vy_m_s";
    for(int j=0;j<m->nq;++j) out << ",qpos_"<<j;
    for(int j=0;j<m->nv;++j) out << ",qvel_"<<j;
    out << '\n';
    const double rest=qref[shoulderQpos];
    std::vector<double> targetPos=qref;
    std::vector<double> tangent(m->nv), state(2*m->nv);
    std::vector<double> lower(m->nu),upper(m->nu);
    for (int i=0;i<m->nu;++i) {
        // Unrestricted actuators use infinite control bounds.
        const bool limited=m->actuator_ctrllimited[i] != 0;
        lower[i]=limited ? m->actuator_ctrlrange[2*i] : -std::numeric_limits<double>::infinity();
        upper[i]=limited ? m->actuator_ctrlrange[2*i+1] : std::numeric_limits<double>::infinity();
    }
    TrialResults result;
    int previousClip=0;
    double previousPush=0;
    for (int step=0;step<=steps;++step) {
        mj_forward(m,d.get());
        if (display && !display(m,d.get()))
            throw std::runtime_error("Live viewer closed before simulation completed");
        const double t=d->time;
        const double offset=armEnabled ? armOffset(t,.35) : 0.;
        const double target=rest+offset;
        const double actual=d->qpos[shoulderQpos];
        const double tilt=std::acos(std::clamp(static_cast<double>(d->xmat[9*torso+8]),-1.0,1.0));
        const double z=d->qpos[2];
        const auto feet=countLoadedFeet(m,d.get());
        const bool fell=z<.8 || tilt>.6;
        if (fell && result.firstFall<0) result.firstFall=t;
        result.contactLoss += (feet.left<2 || feet.right<2);
        result.maxTilt=std::max(result.maxTilt,tilt);
        result.minHeight=std::min(result.minHeight,z);
        if (armEnabled) result.peakArmMotion=std::max(result.peakArmMotion,std::abs(actual-rest));
        if (armEnabled && t>=2.0 && t<3.0) {
            result.maxHoldError=std::max(result.maxHoldError,std::abs(target-actual));
            result.maxHoldMotion=std::max(result.maxHoldMotion,std::abs(actual-rest));
        }
        if (armEnabled) result.finalError=std::abs(actual-rest);
        double maxCtrl=0;
        for (int a=0;a<m->nu;++a) maxCtrl=std::max(maxCtrl,std::abs(static_cast<double>(d->ctrl[a])));
        out << t << ',' << (armEnabled?phase(t):"baseline") << ',' << target << ',' << actual << ',' << target-actual
            << ',' << z << ',' << tilt << ',' << int(fell) << ',' << feet.left << ',' << feet.right
            << ',' << previousClip << ',' << previousPush << ',' << maxCtrl
            << ',' << d->qpos[0] << ',' << d->qpos[1] << ',' << d->qvel[0] << ',' << d->qvel[1];
        for(int j=0;j<m->nq;++j) out << ',' << d->qpos[j];
        for(int j=0;j<m->nv;++j) out << ',' << d->qvel[j];
        out << '\n';
        if(step==steps) break;
        // MuJoCo tangent-space position difference, including free-root orientation.
        targetPos=qref;
        targetPos[shoulderQpos]=rest+(armEnabled?armOffset(t,.35):0.);
        mj_differentiatePos(m,tangent.data(),1.0,targetPos.data(),d->qpos);
        std::copy(tangent.begin(),tangent.end(),state.begin());
        std::copy(d->qvel,d->qvel+m->nv,state.begin()+m->nv);
        auto raw=control(uref,K,state,lower,upper);
        if(armEnabled) {
            raw[shoulderActuator]+=shoulderAssist(targetPos[shoulderQpos],actual,
                                    d->qvel[shoulderDof],25.0,3.0,lever,.60);
        }
        previousClip=0;
        for(int a=0;a<m->nu;++a) {
            const double clipped=std::clamp(raw[a],lower[a],upper[a]);
            previousClip |= int(std::abs(raw[a]-clipped)>1e-8);
            d->ctrl[a]=clipped;
        }
        result.clipped += previousClip;
        // Apply +15 N along world X, 2.5 <= t < 2.65, in the push trial.
        std::fill(d->xfrc_applied,d->xfrc_applied+6*m->nbody,0.0);
        previousPush=(push>0 && t>=2.5 && t<2.65)?push:0.0;
        d->xfrc_applied[6*torso]=previousPush;
        result.pushSteps+=int(previousPush>0);
        mj_step(m,d.get());
    }
    std::cout << file.filename().string() << ": fall=" << (result.firstFall<0?"none":std::to_string(result.firstFall))
              << " tilt_max=" << result.maxTilt << " contact_loss=" << result.contactLoss
              << " clipped=" << result.clipped << " push_steps=" << result.pushSteps
              << " hold_error=" << result.maxHoldError << " arm_motion=" << result.maxHoldMotion << '\n';
    return result;
}
int main(int argc,char** argv) {
    try {
        if (argc!=2 && argc!=3) {
            std::cerr << "Usage: humanoid_lqr_cpp models/humanoid.xml [--live]\n";
            return 2;
        }
        const bool live = argc==3 && std::strcmp(argv[2], "--live")==0;
        if (argc==3 && !live) throw std::runtime_error("Unknown option; use --live");
#ifndef _WIN32
        if (live) throw std::runtime_error("--live currently supports native Windows only");
#endif
        const fs::path modelPath=argv[1];
        char error[1024]{};
        std::unique_ptr<mjModel,ModelDel> m(mj_loadXML(modelPath.string().c_str(),nullptr,error,sizeof(error)));
        if(!m) throw std::runtime_error(std::string("Cannot load MuJoCo model: ")+error);
        if(m->nq!=28 || m->nv!=27 || m->nu!=21)
            throw std::runtime_error("Model topology mismatch: expected nq=28,nv=27,nu=21");
        const auto native=humanoid_native::compute(m.get());
        const auto& qref=native.qref;
        const auto& uref=native.uref;
        const auto& K=native.gains;
        const int torso=mj_name2id(m.get(),mjOBJ_BODY,"torso");
        const int joint=mj_name2id(m.get(),mjOBJ_JOINT,"shoulder1_right");
        const int actuator=mj_name2id(m.get(),mjOBJ_ACTUATOR,"shoulder1_right");
        if (torso<0 || joint<0 || actuator<0) throw std::runtime_error("Missing torso or right shoulder names");
        const int qidx=m->jnt_qposadr[joint], didx=m->jnt_dofadr[joint];
        if(m->actuator_trnid[2*actuator]!=joint)
            throw std::runtime_error("Shoulder actuator is not mapped to shoulder1_right joint");
        // Direct joint motor's first gear coefficient is the moment arm (20 here).
        // A model with complex tendons/transmissions needs another mapping.
        if(m->actuator_trntype[actuator]!=mjTRN_JOINT)
            throw std::runtime_error("Expected direct joint motor transmission");
        const double lever=m->actuator_gear[actuator * 6];
        if(!std::isfinite(lever) || std::abs(lever)<1e-8)
            throw std::runtime_error("Invalid shoulder gear/moment arm");
        std::cout << "MuJoCo " << mj_versionString() << " | nq="<<m->nq<<" nv="<<m->nv<<" nu="<<m->nu
                  << " | shoulder moment arm="<<lever<<"\n";
        const auto stand=runTrial(m.get(),qref,uref,K,"humanoid_cpp_stand_baseline.csv",false,0,
                                  torso,qidx,didx,actuator,lever);
        // --live draws the actual C++ simulation in a native Win32 OpenGL window.
        // Rendering and simulation are both native C++.
        std::function<bool(const mjModel*, mjData*)> display;
#ifdef _WIN32
        std::unique_ptr<HumanoidWin32Viewer> viewer;
        if (live) {
            viewer = std::make_unique<HumanoidWin32Viewer>(m.get());
            display = [&viewer](const mjModel* model, mjData* data) {
                return viewer->draw(model, data);
            };
            std::cout << "Running C++ arm simulation live (5 simulated seconds). "
                         "Drag mouse to rotate; wheel to zoom; Esc to close.\n";
        }
#endif
        const auto arm=runTrial(m.get(),qref,uref,K,"humanoid_cpp_raise_hold_return.csv",true,0,
                                torso,qidx,didx,actuator,lever,display);
#ifdef _WIN32
        if (viewer) {
            std::cout << "Live C++ simulation complete. Close the window or press Esc.\n";
            viewer->holdUntilClosed();
            viewer.reset();
        }
#endif
        const auto push=runTrial(m.get(),qref,uref,K,"humanoid_cpp_arm_push_headless.csv",true,15,
                                 torso,qidx,didx,actuator,lever);
        const bool upright=stand.firstFall<0 && arm.firstFall<0 && push.firstFall<0 &&
                           stand.contactLoss==0 && arm.contactLoss==0 && push.contactLoss==0 &&
                           stand.clipped==0 && arm.clipped==0 && push.clipped==0;
        const bool visible=arm.maxHoldMotion>=.12 && push.maxHoldMotion>=.12;
        std::cout << "Upright screen: "<<(upright?"PASS":"FAIL")
                  << " | Visible arm screen: "<<(visible?"PASS":"FAIL")
                  << " | Tracking threshold not yet verified in C++\n";
        return upright && visible ? 0 : 1;
    } catch(const std::exception& e) {
        std::cerr << "C++ LQR port error: " << e.what() << '\n';
        return 2;
    }
}
