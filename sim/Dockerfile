# ArduPilot SITL (ArduCopter, stable branch) - headless simulator
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        lsb-release sudo tzdata git ca-certificates bash-completion \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m -s /bin/bash ardupilot \
    && echo "ardupilot ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ardupilot
USER ardupilot
ENV USER=ardupilot
WORKDIR /home/ardupilot

RUN git clone --depth 1 --branch ArduCopter-stable \
        --recurse-submodules --shallow-submodules \
        https://github.com/ArduPilot/ardupilot.git

WORKDIR /home/ardupilot/ardupilot

# SITL only: skip ARM toolchain, graphics and coverage tooling
ENV SKIP_AP_EXT_ENV=1 SKIP_AP_GRAPHIC_ENV=1 SKIP_AP_COV_ENV=1 \
    SKIP_AP_GIT_CHECK=1 DO_AP_STM_ENV=0
RUN Tools/environment_install/install-prereqs-ubuntu.sh -y
ENV PATH="/home/ardupilot/.local/bin:${PATH}"

RUN ./waf configure --board sitl && ./waf copter

COPY --chown=ardupilot:ardupilot courier.parm courier-quad.json ./
COPY --chown=ardupilot:ardupilot scripts ./scripts

# serial0 "tcp:0" (no ":wait"): the simulation starts without waiting for a client.
# lat,lon,alt(m),heading - overridden from docker-compose.yml
ENV SITL_HOME="41.0250,29.1000,100,0"
EXPOSE 5760
CMD ["bash", "-c", "build/sitl/bin/arducopter --model quad:courier-quad.json --speedup 1 --home ${SITL_HOME} --defaults Tools/autotest/default_params/copter.parm,courier.parm --serial0 tcp:0 -I0"]
