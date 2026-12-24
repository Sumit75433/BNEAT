#include "../fsw/state_machine.hpp"
#include <cstdio>
#include <iostream>
#include <sstream>
#include <string>

int main(int argc, char** argv) {
    double ground_alt = 430.0;
    double main_agl = 500.0;
    bool two_stage = true;
    bool auto_arm = true;

    if (argc >= 2) ground_alt = std::stod(argv[1]);
    if (argc >= 3) main_agl = std::stod(argv[2]);
    if (argc >= 4) two_stage = (std::stoi(argv[3]) != 0);
    if (argc >= 5) auto_arm = (std::stoi(argv[4]) != 0);

    bneat::fsw::FlightComputer fc(ground_alt, main_agl, two_stage);
    if (auto_arm) fc.arm(true);

    std::string line;
    while (std::getline(std::cin, line)) {
        if (line.empty()) continue;
        if (line == "ARM_OK")    { fc.arm(true);  continue; }
        if (line == "ARM_FAIL")  { fc.arm(false); continue; }
        if (line == "DISARM")    { fc.disarm();   continue; }

        double t_s = 0.0, az = 0.0, p = 101325.0, tilt = 0.0;
        char c1, c2, c3;
        std::istringstream iss(line);
        if (!(iss >> t_s >> c1 >> az >> c2 >> p >> c3 >> tilt)) continue;

        const auto tlm = fc.step({t_s, az, p, tilt});
        std::printf("%u,%d,%d,%d,%.6f\n",
                    static_cast<unsigned>(tlm.state),
                    static_cast<int>(tlm.baro_gated),
                    static_cast<int>(tlm.drogue_fired),
                    static_cast<int>(tlm.main_fired),
                    tlm.alt_m);
    }
    return 0;
}
