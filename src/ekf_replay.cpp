// ekf_replay: feed recorded per-tick inputs through cCombinedVehicleModel, the same filter code
// kalman_pos_node runs, and write the estimated states.
//
// It reproduces what cPositionEstimation::iterateEstimation does on every timer tick
// (first-iteration init, GNSS covariance into R, model switching), with a fixed Ts and
// without reset or orientation estimation. scripts/ekf_tuner.py uses it (--verify) to check
// that its Python port of the filter gives the same result as the compiled C++ code.
//
// Usage:
//   ekf_replay INPUT.csv OUTPUT.csv [key=value ...]
// INPUT columns (one header line, then one row per tick):
//   gnss,steer_signal,v,a_long,a_lat,a_vert,w_roll,w_pitch,w_yaw,x1,y1,z1,yaw1,cov_x,cov_y
// OUTPUT columns:
//   beta,yaw_rate,yaw,lat_acc,x,y,v_long,v_lat
// keys:
//   ts, kin_limit, c1, c2, m, jz, l1, l2, swr
//   ekf_q_dyn_gnss, ekf_r_dyn_gnss, ... : comma-separated Q/R diagonals, the same as the
//   node's ekf_* parameters (cCombinedVehicleModel::setEKFMatrixDiagonal)

#include <boost/numeric/ublas/io.hpp>
#include <boost/numeric/ublas/matrix.hpp>
#include <boost/numeric/ublas/vector.hpp>

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "CombinedVehicleModel.h"

namespace {

std::vector<double> parseList(const std::string &pText) {
    std::vector<double> lOut;
    std::stringstream lSs(pText);
    std::string lItem;
    while (std::getline(lSs, lItem, ',')) {
        if (!lItem.empty()) {
            lOut.push_back(std::stod(lItem));
        }
    }
    return lOut;
}

}  // namespace

int main(int argc, char **argv) {
    if (argc < 3) {
        std::cerr << "usage: ekf_replay INPUT.csv OUTPUT.csv [key=value ...]\n";
        return 2;
    }
    std::map<std::string, std::string> lArgs;
    for (int i = 3; i < argc; i++) {
        std::string lArg(argv[i]);
        size_t lEq = lArg.find('=');
        if (lEq == std::string::npos) {
            std::cerr << "bad argument: " << lArg << "\n";
            return 2;
        }
        lArgs[lArg.substr(0, lEq)] = lArg.substr(lEq + 1);
    }
    auto num = [&](const std::string &pKey, double pDefault) {
        return lArgs.count(pKey) ? std::stod(lArgs[pKey]) : pDefault;
    };

    sVehicleParameters lVehicle;
    lVehicle.iC1_d  = num("c1", 3000);
    lVehicle.iC2_d  = num("c2", 3000);
    lVehicle.iM_d   = num("m", 180);
    lVehicle.iJz_d  = num("jz", 270);
    lVehicle.iL1_d  = num("l1", 0.624);
    lVehicle.iL2_d  = num("l2", 0.676);
    lVehicle.iSwr_d = num("swr", 1);
    const double lTs_d = num("ts", 0.05);
    // initEstimation() takes kinematic_model_max_speed as float
    const double lKinLimit_d = static_cast<float>(num("kin_limit", 0.3));

    cCombinedVehicleModel lModel(lVehicle);
    // as kalman_pos_node does after initEstimation(): applied again by initEKFMatrices()
    for (const std::string &lName : cCombinedVehicleModel::ekfMatrixNames()) {
        const std::string lKey = "ekf_" + lName;
        std::string lError;
        if (lArgs.count(lKey) && !lModel.setEKFMatrixDiagonal(lName, parseList(lArgs[lKey]), &lError)) {
            std::cerr << lError << "\n";
            return 2;
        }
    }

    std::ifstream lIn(argv[1]);
    std::ofstream lOut(argv[2]);
    if (!lIn || !lOut) {
        std::cerr << "cannot open input or output file\n";
        return 2;
    }
    lOut << "beta,yaw_rate,yaw,lat_acc,x,y,v_long,v_lat\n" << std::setprecision(17);

    std::string lLine;
    std::getline(lIn, lLine);  // header
    bool lFirst_b = true;
    while (std::getline(lIn, lLine)) {
        std::vector<double> c = parseList(lLine);
        if (c.size() < 15) {
            continue;
        }
        const bool lGNSS_b = c[0] != 0.0;
        lModel.setMeasuredValuesGNSS(c[9], c[10], c[11], c[12]);
        lModel.setMeasuredValuesIMU(c[3], c[4], c[5], c[6], c[7], c[8]);
        lModel.setMeasuredValuesVehicleState(c[1], c[2]);

        if (lFirst_b) {
            // cPositionEstimation::iterateEstimation, first iteration
            lModel.initEKFMatrices();
            lModel.setPrevEKFMatrices();
            lModel.setPrevMeasuredValues();
            lModel.setPositionCovariance(c[13], c[14], c[13], c[14]);
            const sMeasuredValues &m = lModel.iMeasuredValues_s;
            lModel.setModelStates(0, m.iYawRate_d, m.iYawAngle1_d, m.iLateralAcceleration_d,
                                  lGNSS_b ? m.iPosition1X_d : 0, lGNSS_b ? m.iPosition1Y_d : 0,
                                  m.iVehicleSpeed_d, 0);
            lFirst_b = false;
        }

        lModel.iterateModel(lTs_d, false, lGNSS_b, false, lKinLimit_d);

        sModelStates s;
        lModel.getModelStates(&s);
        lOut << s.iBeta_d << ',' << s.iYawRate_d << ',' << s.iYawAngle_d << ','
             << s.iLateralAcceleration_d << ',' << s.iPositionX_d << ',' << s.iPositionY_d << ','
             << s.iLongitudinalVelocity_d << ',' << s.iLateralVelocity_d << '\n';
    }
    return 0;
}
