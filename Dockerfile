FROM registry.access.redhat.com/ubi8/ubi:8.10 AS build

RUN dnf -y install \
        cmake \
        gcc-c++ \
        make \
    && dnf clean all \
    && rm -rf /var/cache/dnf

WORKDIR /opt/gncsim

COPY CMakeLists.txt ./
COPY src ./src
COPY lib ./lib
COPY tests ./tests
COPY scenarios ./scenarios

RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build \
    && ctest --test-dir build --output-on-failure

FROM registry.access.redhat.com/ubi8/ubi:8.10

COPY --from=build /opt/gncsim/build/bin/gncsim /usr/local/bin/gncsim
COPY scenarios /opt/gncsim/scenarios

WORKDIR /opt/gncsim

ENTRYPOINT ["/usr/local/bin/gncsim"]
CMD ["--6dof"]
