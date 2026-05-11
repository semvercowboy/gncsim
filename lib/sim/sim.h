#pragma once

#include <string>

namespace sim {

enum class Mode {
    ThreeDof,
    SixDof
};

struct Options {
    Mode mode;
    bool valid;
};

Options parse_args(int argc, char** argv);
std::string usage(const char* program);
int run(Mode mode);

}
