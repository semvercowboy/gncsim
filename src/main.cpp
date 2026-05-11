#include <iostream>

#include "sim.h"

int main(int argc, char** argv) {
    const sim::Options options = sim::parse_args(argc, argv);
    if (!options.valid) {
        std::cout << sim::usage(argv[0]) << "\n";
        return 1;
    }

    return sim::run(options.mode);
}
