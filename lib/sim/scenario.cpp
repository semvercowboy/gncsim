#include "scenario.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <sstream>
#include <string>
#include <cstdlib>

#include "constants.h"

namespace sim {
namespace {

constexpr double RAD_PER_DEG = 3.14159265358979323846 / 180.0;

std::string read_file(const std::string& path) {
    std::ifstream in(path);
    std::ostringstream buffer;
    buffer << in.rdbuf();
    return buffer.str();
}

bool find_key(const std::string& text, const std::string& key, size_t& value_pos) {
    const std::string quoted = "\"" + key + "\"";
    const size_t key_pos = text.find(quoted);
    if (key_pos == std::string::npos) return false;
    const size_t colon = text.find(':', key_pos + quoted.size());
    if (colon == std::string::npos) return false;
    value_pos = colon + 1;
    while (value_pos < text.size() && std::isspace(static_cast<unsigned char>(text[value_pos])))
        ++value_pos;
    return value_pos < text.size();
}

bool parse_number_at(const std::string& text, size_t pos, double& value) {
    const char* begin = text.c_str() + pos;
    char* end = nullptr;
    value = std::strtod(begin, &end);
    return end != begin;
}

bool get_number(const std::string& text, const std::string& key, double& value) {
    size_t pos = 0;
    return find_key(text, key, pos) && parse_number_at(text, pos, value);
}

bool get_string(const std::string& text, const std::string& key, std::string& value) {
    size_t pos = 0;
    if (!find_key(text, key, pos) || text[pos] != '"') return false;
    const size_t end = text.find('"', pos + 1);
    if (end == std::string::npos) return false;
    value = text.substr(pos + 1, end - pos - 1);
    return true;
}

bool get_array3(const std::string& text, const std::string& key, double& x, double& y, double& z) {
    size_t pos = 0;
    if (!find_key(text, key, pos) || text[pos] != '[') return false;

    ++pos;
    if (!parse_number_at(text, pos, x)) return false;
    pos = text.find(',', pos);
    if (pos == std::string::npos) return false;

    if (!parse_number_at(text, pos + 1, y)) return false;
    pos = text.find(',', pos + 1);
    if (pos == std::string::npos) return false;

    return parse_number_at(text, pos + 1, z);
}

bool apply_mode(const std::string& text, Scenario& scenario, std::string& error) {
    std::string mode;
    if (!get_string(text, "mode", mode)) return true;
    if (mode == "3dof") {
        scenario.mode = Mode::ThreeDof;
        return true;
    }
    if (mode == "6dof") {
        scenario.mode = Mode::SixDof;
        return true;
    }
    error = "mode must be \"3dof\" or \"6dof\"";
    return false;
}

}  // namespace

Scenario default_scenario() {
    return {
        Mode::ThreeDof,
        0.1,
        12.0,
        30.0,
        3.0,
        {0.0, 0.0, 0.0, 5.0, 3.0, -5.0},
        5.0 * RAD_PER_DEG,
        35.0 * RAD_PER_DEG,
        34.0 * RAD_PER_DEG,
        {3000.0, 2000.0, -2500.0, 0.0, 0.0, 0.0},
        {MASS, THRUST, {12.0, 50.0, 50.0}}
    };
}

bool load_scenario(const std::string& path, Scenario& scenario, std::string& error) {
    const std::string text = read_file(path);
    if (text.empty()) {
        error = "could not read scenario file: " + path;
        return false;
    }

    if (!apply_mode(text, scenario, error)) return false;

    get_number(text, "dt", scenario.dt);
    get_number(text, "burn_time", scenario.burn_time);
    get_number(text, "end_time", scenario.end_time);
    get_number(text, "nav_constant", scenario.nav_constant);
    get_number(text, "mass", scenario.vehicle.mass);
    get_number(text, "thrust", scenario.vehicle.thrust);

    get_array3(text, "initial_position", scenario.initial_state.x, scenario.initial_state.y, scenario.initial_state.z);
    get_array3(text, "initial_velocity", scenario.initial_state.vx, scenario.initial_state.vy, scenario.initial_state.vz);

    double roll_deg = scenario.initial_roll / RAD_PER_DEG;
    double pitch_deg = scenario.initial_pitch / RAD_PER_DEG;
    double yaw_deg = scenario.initial_yaw / RAD_PER_DEG;
    if (get_array3(text, "initial_attitude_deg", roll_deg, pitch_deg, yaw_deg)) {
        scenario.initial_roll = roll_deg * RAD_PER_DEG;
        scenario.initial_pitch = pitch_deg * RAD_PER_DEG;
        scenario.initial_yaw = yaw_deg * RAD_PER_DEG;
    }

    get_array3(text, "target_position", scenario.target.x, scenario.target.y, scenario.target.z);
    get_array3(text, "target_velocity", scenario.target.vx, scenario.target.vy, scenario.target.vz);
    get_array3(text, "inertia", scenario.vehicle.inertia.ix, scenario.vehicle.inertia.iy, scenario.vehicle.inertia.iz);

    if (scenario.dt <= 0.0 || scenario.end_time <= 0.0 || scenario.vehicle.mass <= 0.0) {
        error = "scenario contains non-positive dt, end_time, or mass";
        return false;
    }

    return true;
}

}
