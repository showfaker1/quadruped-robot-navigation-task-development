#include <iostream>
#include "core/localization/pose_graph/pgo.h"

int main() {
    lightning::loc::PGO pgo;
    for (int reset = 0; reset < 2; ++reset) {
        pgo.Reset();
        lightning::NavState dr;
        dr.timestamp_ = 10.0;
        pgo.ProcessDR(dr);
        dr.timestamp_ = 10.2;
        pgo.ProcessDR(dr);

        lightning::loc::LocalizationResult match;
        match.timestamp_ = 10.1;
        match.lidar_loc_valid_ = true;
        match.confidence_ = 2.1;
        if (!pgo.ProcessLidarLoc(match) || pgo.GetCurrentPGOFrame() == nullptr) {
            std::cerr << "DR-only frame rejected after reset " << reset << '\n';
            return 1;
        }
    }
    std::cout << "PGO_EMPTY_LIDAR_ODOM_GUARD_OK\n";
    return 0;
}
