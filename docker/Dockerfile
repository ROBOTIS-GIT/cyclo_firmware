# SPDX-License-Identifier: Apache-2.0
# The default target only needs this directory. Use BuildKit for the optional stages.
FROM node:24-trixie-slim@sha256:dba4ec110a0d6a2f5c030319586a231e634325e344b80577e25f9cbf303aa6f7 AS node-base

FROM node-base AS toolchain
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential ca-certificates cmake curl git python3 xz-utils \
    && rm -rf /var/lib/apt/lists/*

# Arm GNU Toolchain 14.3.Rel1. Check the archive before extracting it.
RUN set -eu; \
    case "$(dpkg --print-architecture)" in \
        amd64) host=x86_64; sha=8f6903f8ceb084d9227b9ef991490413014d991874a1e34074443c2a72b14dbd ;; \
        arm64) host=aarch64; sha=2d465847eb1d05f876270494f51034de9ace9abe87a4222d079f3360240184d3 ;; \
        *) echo "Expected Linux amd64 or arm64" >&2; exit 1 ;; \
    esac; \
    curl -fsSL --retry 3 --proto '=https' \
        "https://developer.arm.com/-/media/Files/downloads/gnu/14.3.rel1/binrel/arm-gnu-toolchain-14.3.rel1-${host}-arm-none-eabi.tar.xz" \
        -o /tmp/arm.tar.xz; \
    echo "$sha  /tmp/arm.tar.xz" | sha256sum -c -; \
    mkdir /opt/arm; \
    tar -xJf /tmp/arm.tar.xz -C /opt/arm --strip-components=1; \
    rm /tmp/arm.tar.xz

ENV PATH="/opt/arm/bin:${PATH}" HOME=/tmp
USER node
WORKDIR /work
CMD ["make"]

# BuildKit skips these stages for the original tools/docker-only build.
# Compose uses the repository root with Dockerfile.dockerignore.
FROM node-base AS sdk
WORKDIR /opt/cyclo/sdk
COPY tools/sdk/package*.json ./
RUN npm ci --ignore-scripts --no-audit --no-fund
COPY tools/sdk/tsconfig.json ./
COPY tools/sdk/src/ src/
RUN npm run build && chmod +x dist/cli.js

FROM sdk AS runtime-sdk
RUN npm prune --omit=dev --offline --ignore-scripts --no-audit --no-fund

FROM toolchain AS dev
USER root
COPY --from=sdk /opt/cyclo/sdk /opt/cyclo/sdk
# The candidate packager runs npm ci in an independent Git archive.
COPY --from=sdk /root/.npm/_cacache/ /opt/cyclo/npm/_cacache/
COPY docker/doctor.sh /usr/local/bin/cyclo-doctor
RUN chmod +x /usr/local/bin/cyclo-doctor && ln -s /opt/cyclo/sdk/dist/cli.js /usr/local/bin/cyclo-firmware
ARG TARGETPLATFORM
RUN --mount=type=bind,target=/inputs \
    /inputs/docker/image-key.sh "$TARGETPLATFORM" dev > /opt/cyclo/image-key
USER node

FROM node-base AS device
RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates curl python3-venv libusb-1.0-0 \
    && rm -rf /var/lib/apt/lists/*
ENV PATH="/opt/venv/bin:$PATH" HOME=/tmp PYTHONDONTWRITEBYTECODE=1 \
    PYOCD_PROJECT_DIR=/opt/cyclo/packs CYCLO_FIXED_USB=1
COPY docker/requirements.txt /opt/cyclo/
RUN python3 -m venv /opt/venv && pip install --no-cache-dir --disable-pip-version-check \
      --require-hashes --only-binary=:all: -r /opt/cyclo/requirements.txt && pip check

# Keep the vendor archives intact. Direct paths avoid any pack manager index.
WORKDIR /opt/cyclo/packs
COPY docker/packs.sha256 .
RUN set -eu; \
    echo 'pack:' > pyocd.yaml; \
    while read -r hash file; do \
        case "$file" in \
            STMicroelectronics.*) base=https://developer.st.com/st-pack-server/api/v1/pack ;; \
            Keil.*) base=https://www.keil.com/pack ;; \
            *) exit 1 ;; \
        esac; \
        curl -fsSL --proto '=https' --retry 3 --max-time 120 -o "$file" "$base/$file"; \
        echo "  - $PWD/$file" >> pyocd.yaml; \
    done < packs.sha256; \
    sha256sum -c packs.sha256

COPY --from=toolchain /opt/arm/bin/arm-none-eabi-objcopy /usr/local/bin/
COPY --from=runtime-sdk /opt/cyclo/sdk /opt/cyclo/sdk
COPY LICENSE /opt/cyclo/
COPY tools/host/ /opt/cyclo/tools/host/
COPY scripts/ /opt/cyclo/scripts/
RUN set -eu; cd /opt/cyclo/scripts; \
    chmod +x robots/k1/*.sh k1_imu_rev07/*.sh; \
    ln -s "$PWD/robots/k1/flash_c5_app.sh" /usr/local/bin/cyclo-flash-c5; \
    ln -s "$PWD/robots/k1/flash_h5_app.sh" /usr/local/bin/cyclo-flash-h5; \
    ln -s "$PWD/k1_imu_rev07/flash_app.sh" /usr/local/bin/cyclo-flash-imu; \
    ln -s "$PWD/robots/k1/provision_new_board.sh" /usr/local/bin/cyclo-provision-hat; \
    ln -s "$PWD/k1_imu_rev07/provision.sh" /usr/local/bin/cyclo-provision-imu; \
    ln -s "$PWD/robots/k1/flash_radiomaster.sh" /usr/local/bin/cyclo-stage-pocket
COPY tools/verify_firmware.py /usr/local/bin/verify-firmware
COPY docker/doctor.sh /usr/local/bin/cyclo-doctor
RUN chmod +x /usr/local/bin/cyclo-doctor /usr/local/bin/verify-firmware && \
    ln -s /opt/cyclo/sdk/dist/cli.js /usr/local/bin/cyclo-firmware
ARG TARGETPLATFORM
RUN --mount=type=bind,target=/inputs \
    /inputs/docker/image-key.sh "$TARGETPLATFORM" device > /opt/cyclo/image-key
WORKDIR /work
USER node
CMD ["cyclo-doctor", "device"]

# Keep "docker build tools/docker" a build-only image.
FROM toolchain AS build
