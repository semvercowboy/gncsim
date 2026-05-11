FROM registry.access.redhat.com/ubi8/ubi:8.10

RUN dnf -y install \
        cmake \
        gcc-c++ \
        git \
        gdb \
        make \
        openssh-clients \
        python3 \
    && dnf clean all \
    && rm -rf /var/cache/dnf

WORKDIR /workspace/gncsim
