#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "dynamics.h"
#include "guidance.h"
#include "nav.h"
#include "scenario.h"
#include "sim.h"
#include "telemetry.h"

namespace {

bool near(double actual, double expected, double tol) {
    return std::abs(actual - expected) <= tol;
}

void require(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << "\n";
        std::exit(1);
    }
}

void check_zero_dt_is_identity() {
    const dynamics::State s = {1.0, 2.0, -3.0, 4.0, 5.0, -6.0};
    const dynamics::Forces f = {10.0, -5.0, 2.0};
    const dynamics::State next = dynamics::propagate(s, f, 20.0, 0.0);

    require(near(next.x, s.x, 1.0e-12), "zero dt preserves x");
    require(near(next.y, s.y, 1.0e-12), "zero dt preserves y");
    require(near(next.z, s.z, 1.0e-12), "zero dt preserves z");
    require(near(next.vx, s.vx, 1.0e-12), "zero dt preserves vx");
    require(near(next.vy, s.vy, 1.0e-12), "zero dt preserves vy");
    require(near(next.vz, s.vz, 1.0e-12), "zero dt preserves vz");
}

void check_constant_velocity_under_zero_force() {
    const dynamics::State s = {0.0, 0.0, 0.0, 10.0, -2.0, 4.0};
    const dynamics::Forces f = {0.0, 0.0, 0.0};
    const dynamics::State next = dynamics::propagate(s, f, 10.0, 2.5);

    require(near(next.x, 25.0, 1.0e-12), "zero force advances x by vx*dt");
    require(near(next.y, -5.0, 1.0e-12), "zero force advances y by vy*dt");
    require(near(next.z, 10.0, 1.0e-12), "zero force advances z by vz*dt");
    require(near(next.vx, 10.0, 1.0e-12), "zero force preserves vx");
    require(near(next.vy, -2.0, 1.0e-12), "zero force preserves vy");
    require(near(next.vz, 4.0, 1.0e-12), "zero force preserves vz");
}

void check_sixdof_zero_dt_is_identity() {
    const dynamics::SixDofState s = {
        1.0, 2.0, -3.0, 4.0, 5.0, -6.0,
        0.1, 0.2, 0.3, 0.01, 0.02, 0.03
    };
    const dynamics::Forces f = {10.0, -5.0, 2.0};
    const dynamics::Moments m = {1.0, 2.0, 3.0};
    const dynamics::Inertia inertia = {5.0, 6.0, 7.0};
    const dynamics::SixDofState next = dynamics::propagate6dof(s, f, m, 20.0, inertia, 0.0);

    require(near(next.roll, s.roll, 1.0e-12), "6DOF zero dt preserves roll");
    require(near(next.pitch, s.pitch, 1.0e-12), "6DOF zero dt preserves pitch");
    require(near(next.yaw, s.yaw, 1.0e-12), "6DOF zero dt preserves yaw");
    require(near(next.p, s.p, 1.0e-12), "6DOF zero dt preserves p");
    require(near(next.q, s.q, 1.0e-12), "6DOF zero dt preserves q");
    require(near(next.r, s.r, 1.0e-12), "6DOF zero dt preserves r");
}

void check_pursuit_points_at_target() {
    const dynamics::State truth = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const nav::NavState nav_state = nav::init(truth);
    const guidance::Target target = {100.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const guidance::AccelCmd cmd = guidance::pursuit(nav_state, target, 20.0);

    require(near(cmd.ax, 20.0, 1.0e-12), "pursuit command points along target x");
    require(near(cmd.ay, 0.0, 1.0e-12), "pursuit command has no y component");
    require(near(cmd.az, 0.0, 1.0e-12), "pursuit command has no z component");
}

void check_parse_args() {
    const char* argv[] = {
        "gncsim",
        "--6dof",
        "--target-vel",
        "-20,5,0",
        "--csv",
        "/tmp/gncsim-test.csv"
    };
    const sim::Options options = sim::parse_args(6, const_cast<char**>(argv));

    require(options.valid, "parse accepts valid arguments");
    require(options.mode == sim::Mode::SixDof, "parse selects 6DOF");
    require(options.mode_set, "parse records explicit mode");
    require(options.csv_path == "/tmp/gncsim-test.csv", "parse stores CSV path");
    require(options.target_velocity_set, "parse records explicit target velocity");
    require(near(options.target_vx, -20.0, 1.0e-12), "parse target vx");
    require(near(options.target_vy, 5.0, 1.0e-12), "parse target vy");
    require(near(options.target_vz, 0.0, 1.0e-12), "parse target vz");
}

void check_scenario_loader() {
    const std::string path = "/tmp/gncsim-scenario-test.json";
    {
        std::ofstream out(path);
        out << "{\n"
            << "  \"mode\": \"6dof\",\n"
            << "  \"dt\": 0.2,\n"
            << "  \"mass\": 30.0,\n"
            << "  \"target_position\": [1000.0, 200.0, -500.0],\n"
            << "  \"target_velocity\": [-10.0, 1.0, 0.0]\n"
            << "}\n";
    }

    sim::Scenario scenario = sim::default_scenario();
    std::string error;
    require(sim::load_scenario(path, scenario, error), "scenario loader accepts flat JSON");
    require(scenario.mode == sim::Mode::SixDof, "scenario loader sets mode");
    require(near(scenario.dt, 0.2, 1.0e-12), "scenario loader sets dt");
    require(near(scenario.vehicle.mass, 30.0, 1.0e-12), "scenario loader sets mass");
    require(near(scenario.target.x, 1000.0, 1.0e-12), "scenario loader sets target x");
    require(near(scenario.target.vx, -10.0, 1.0e-12), "scenario loader sets target vx");
    std::remove(path.c_str());
}

void check_structured_result() {
    const char* argv[] = {
        "gncsim",
        "--3dof",
        "--target-vel",
        "-20,5,0"
    };
    const sim::Options options = sim::parse_args(4, const_cast<char**>(argv));
    const sim::SimResult result = sim::simulate(options, false);

    require(result.frame_count > 0, "structured result records frames");
    require(result.min_range > 0.0, "structured result records min range");
    require(result.final_time > 0.0, "structured result records final time");
}

void check_csv_writer() {
    const std::string path = "/tmp/gncsim-telemetry-test.csv";
    const std::vector<sim::TelemetryFrame> frames = {
        {0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0,
         0.1, 0.2, 0.3, 100.0, 200.0, -50.0, -10.0, 0.0, 5.0, 123.0}
    };

    require(sim::write_csv(path, frames), "CSV writer succeeds");

    std::ifstream in(path);
    std::string header;
    std::string row;
    std::getline(in, header);
    std::getline(in, row);

    require(header.find("target_vx") != std::string::npos, "CSV header includes target velocity");
    require(row.find("123.000000") != std::string::npos, "CSV row includes range");
    std::remove(path.c_str());
}

}  // namespace

int main() {
    check_zero_dt_is_identity();
    check_constant_velocity_under_zero_force();
    check_sixdof_zero_dt_is_identity();
    check_pursuit_points_at_target();
    check_parse_args();
    check_scenario_loader();
    check_structured_result();
    check_csv_writer();

    std::cout << "All gncsim tests passed\n";
    return 0;
}
