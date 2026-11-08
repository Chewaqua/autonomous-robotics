#include "robotics/model_inspection.hpp"
#include <iomanip>
#include <ostream>
#include <stdexcept>

int checkedHingeId(const mjModel& model, const char* name) {
    const int id = mj_name2id(&model, mjOBJ_JOINT, name);
    if (id < 0 || id >= model.njnt) {
        throw std::runtime_error("Named hinge joint not found");
    }
    if (model.jnt_type[id] != mjJNT_HINGE) {
        throw std::runtime_error("Named joint is not a hinge");
    }
    if (model.jnt_qposadr[id] < 0 || model.jnt_qposadr[id] >= model.nq ||
        model.jnt_dofadr[id] < 0 || model.jnt_dofadr[id] >= model.nv) {
        throw std::runtime_error("Hinge state address out of bounds");
    }
    return id;
}

void writeModelInventory(std::ostream& out, const mjModel& model,
                         const mjData& data, const char* hingeName) {
    const int joint = checkedHingeId(model, hingeName);
    const auto vector = [&out](const mjtNum* values, int count) {
        for (int i = 0; i < count; ++i) out << (i ? " " : "") << values[i];
        out << '\n';
    };
    out << std::setprecision(12)
        << "nq=" << model.nq << " nv=" << model.nv << " njnt=" << model.njnt
        << " nu=" << model.nu << " nsensor=" << model.nsensor << '\n';
    for (int body = 0; body < model.nbody; ++body) {
        const char* name = mj_id2name(&model, mjOBJ_BODY, body);
        out << "body " << body << " " << (name ? name : "(unnamed)")
            << " parent=" << model.body_parentid[body]
            << " mass_kg=" << model.body_mass[body] << " local_com_m=";
        vector(model.body_ipos + 3 * body, 3);
        out << "  principal_inertia_kg_m2=";
        vector(model.body_inertia + 3 * body, 3);
        out << "  inertia_frame_quaternion_wxyz=";
        vector(model.body_iquat + 4 * body, 4);
    }
    const int q = model.jnt_qposadr[joint];
    const int v = model.jnt_dofadr[joint];
    out << "joint " << hingeName << " id=" << joint << " type=" << model.jnt_type[joint]
        << " (hinge) body=" << model.jnt_bodyid[joint] << " local_axis=";
    vector(model.jnt_axis + 3 * joint, 3);
    out << "local_joint_position_m=";
    vector(model.jnt_pos + 3 * joint, 3);
    out << "limited=" << static_cast<int>(model.jnt_limited[joint]) << " stored_range_rad=";
    vector(model.jnt_range + 2 * joint, 2);
    out << "damping_N_m_s_per_rad=" << model.dof_damping[v]
        << "\njnt_qposadr=" << q << " qpos_rad=" << data.qpos[q]
        << "\njnt_dofadr=" << v << " qvel_rad_per_s=" << data.qvel[v]
        << "\ngravity_m_per_s2=";
    vector(model.opt.gravity, 3);
    out << "timestep_s=" << model.opt.timestep << '\n';
    for (int geom = 0; geom < model.ngeom; ++geom) {
        out << "geom " << geom << " type=" << model.geom_type[geom]
            << " body=" << model.geom_bodyid[geom]
            << " contype=" << model.geom_contype[geom]
            << " conaffinity=" << model.geom_conaffinity[geom] << '\n';
    }
}
