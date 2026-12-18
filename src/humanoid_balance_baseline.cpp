#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
using ModelPtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using DataPtr = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

struct StandingState {
    double time = 0.0;
    double rootHeight = 0.0;
    double torsoTilt = 0.0;
    double comX = 0.0;
    double comY = 0.0;
    double comZ = 0.0;
    bool leftContact = false;
    bool rightContact = false;
};

bool isFootGeom(const mjModel* model, int geomId, const std::string& side) {
    const char* name = mj_id2name(model, mjOBJ_GEOM, geomId);
    if (!name) return false;
    const std::string geomName(name);
    return geomName.find("foot") != std::string::npos &&
           geomName.find(side) != std::string::npos;
}

StandingState measure(const mjModel* model, const mjData* data,
                      int torsoId, int rootJointId, int floorId) {
    StandingState state;
    state.time = data->time;
    const int rootQpos = model->jnt_qposadr[rootJointId];
    state.rootHeight = data->qpos[rootQpos + 2];
    const double cosine = std::clamp(static_cast<double>(data->xmat[9 * torsoId + 8]), -1.0, 1.0);
    state.torsoTilt = std::acos(cosine);
    state.comX = data->subtree_com[3 * torsoId];
    state.comY = data->subtree_com[3 * torsoId + 1];
    state.comZ = data->subtree_com[3 * torsoId + 2];

    for (int i = 0; i < data->ncon; ++i) {
        const mjContact& contact = data->contact[i];
        const int otherGeom = contact.geom1 == floorId ? contact.geom2 :
                              contact.geom2 == floorId ? contact.geom1 : -1;
        if (otherGeom < 0) continue;
        state.leftContact |= isFootGeom(model, otherGeom, "left");
        state.rightContact |= isFootGeom(model, otherGeom, "right");
    }
    return state;
}

bool finiteState(const StandingState& state) {
    return std::isfinite(state.time) && std::isfinite(state.rootHeight) &&
           std::isfinite(state.torsoTilt) && std::isfinite(state.comX) &&
           std::isfinite(state.comY) && std::isfinite(state.comZ);
}

void save(std::ofstream& file, const StandingState& state) {
    file << std::setprecision(10) << state.time << ',' << state.rootHeight << ','
         << state.torsoTilt << ',' << state.comX << ',' << state.comY << ','
         << state.comZ << ',' << state.leftContact << ',' << state.rightContact << '\n';
}
}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 2) {
            std::cerr << "Usage: humanoid_balance_baseline <models/humanoid.xml>\n";
            return 1;
        }
        char error[1024] = {};
        ModelPtr model(mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
        if (!model) throw std::runtime_error(std::string("Cannot load humanoid: ") + error);
        DataPtr data(mj_makeData(model.get()), mj_deleteData);
        if (!data) throw std::runtime_error("Cannot allocate simulation data");
        const int torsoId = mj_name2id(model.get(), mjOBJ_BODY, "torso");
        const int rootId = mj_name2id(model.get(), mjOBJ_JOINT, "root");
        const int floorId = mj_name2id(model.get(), mjOBJ_GEOM, "floor");
        if (torsoId < 0 || rootId < 0 || floorId < 0 ||
            model->jnt_type[rootId] != mjJNT_FREE) {
            throw std::runtime_error("Expected original free-root humanoid with torso and floor");
        }
        const std::string csvPath = "humanoid_balance_baseline.csv";
        std::ofstream csv(csvPath);
        if (!csv) throw std::runtime_error("Cannot open CSV for writing");
        csv << "time_s,root_height_m,torso_tilt_rad,com_x_m,com_y_m,com_z_m,left_foot_contact,right_foot_contact\n";
        mj_forward(model.get(), data.get());
        StandingState initial = measure(model.get(), data.get(), torsoId, rootId, floorId);
        if (!finiteState(initial)) throw std::runtime_error("Non-finite initial standing state");
        save(csv, initial);
        bool lostUpright = false;
        double firstLossTime = -1.0;
        StandingState current = initial;
        constexpr double duration = 3.0;
        // Zero control intentionally. This run establishes a measurable baseline, not balance.
        while (data->time < duration - 1e-9) {
            mj_step(model.get(), data.get());
            current = measure(model.get(), data.get(), torsoId, rootId, floorId);
            if (!finiteState(current)) throw std::runtime_error("Non-finite simulated standing state");
            save(csv, current);
            if (!lostUpright && (current.rootHeight < 0.8 || current.torsoTilt > 0.6)) {
                lostUpright = true;
                firstLossTime = current.time;
            }
        }
        std::cout << "Original model: " << argv[1] << '\n'
                  << "Initial root height: " << initial.rootHeight << " m\n"
                  << "Final root height: " << current.rootHeight << " m\n"
                  << "Final torso tilt: " << current.torsoTilt << " rad\n"
                  << "Final COM (world): " << current.comX << ", " << current.comY
                  << ", " << current.comZ << " m\n"
                  << "Final foot contacts (left/right): " << current.leftContact
                  << '/' << current.rightContact << '\n'
                  << "Upright threshold crossed: " << (lostUpright ? "yes" : "no") << '\n';
        if (lostUpright) std::cout << "First threshold crossing: " << firstLossTime << " s\n";
        std::cout << "CSV: " << csvPath << '\n'
                  << "This is an unassisted baseline; no stabilization is implemented.\n";
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
