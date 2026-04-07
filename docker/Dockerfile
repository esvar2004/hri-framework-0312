# ORB-SLAM3 Docker Setup for M1 Mac
# Base: Ubuntu 20.04 (stable with ORB-SLAM3)
# Using native ARM64 to avoid Rosetta emulation issues
FROM --platform=linux/arm64 ubuntu:20.04

# Prevent interactive prompts during installation
ENV DEBIAN_FRONTEND=noninteractive
ENV TZ=UTC

# Install basic dependencies (including pybind11 for Python bindings)
RUN apt-get update && apt-get install -y \
    git \
    cmake \
    build-essential \
    libgtk2.0-dev \
    pkg-config \
    libavcodec-dev \
    libavformat-dev \
    libswscale-dev \
    python3-dev \
    python3-numpy \
    python3-pip \
    pybind11-dev \
    libtbb2 \
    libtbb-dev \
    libjpeg-dev \
    libpng-dev \
    libtiff-dev \
    libdc1394-22-dev \
    wget \
    unzip \
    libglew-dev \
    libboost-all-dev \
    libssl-dev \
    libeigen3-dev \
    vim \
    nano \
    && rm -rf /var/lib/apt/lists/*

# Set working directory
WORKDIR /root

# Install OpenCV 4.5.5 (compatible with ORB-SLAM3)
RUN wget -O opencv.zip https://github.com/opencv/opencv/archive/4.5.5.zip && \
    wget -O opencv_contrib.zip https://github.com/opencv/opencv_contrib/archive/4.5.5.zip && \
    unzip opencv.zip && \
    unzip opencv_contrib.zip && \
    cd opencv-4.5.5 && \
    mkdir build && cd build && \
    cmake -D CMAKE_BUILD_TYPE=RELEASE \
          -D CMAKE_INSTALL_PREFIX=/usr/local \
          -D OPENCV_EXTRA_MODULES_PATH=../../opencv_contrib-4.5.5/modules \
          -D WITH_TBB=ON \
          -D WITH_V4L=ON \
          -D WITH_OPENGL=ON \
          -D BUILD_EXAMPLES=OFF \
          -D BUILD_TESTS=OFF \
          -D BUILD_PERF_TESTS=OFF .. && \
    make -j3 && \
    make install && \
    ldconfig && \
    cd /root && \
    rm -rf opencv.zip opencv_contrib.zip opencv-4.5.5 opencv_contrib-4.5.5

# Install Pangolin (visualization library) with EGL support for headless rendering
RUN apt-get update && apt-get install -y \
    libegl1-mesa-dev \
    libgles2-mesa-dev \
    libwayland-dev \
    libxkbcommon-dev \
    wayland-protocols \
    && rm -rf /var/lib/apt/lists/*

RUN git clone --recursive https://github.com/stevenlovegrove/Pangolin.git && \
    cd Pangolin && \
    git checkout v0.6 && \
    mkdir build && cd build && \
    cmake .. \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_PANGOLIN_PYTHON=OFF \
        -DBUILD_EXAMPLES=OFF \
        -DBUILD_TOOLS=OFF && \
    make -j3 && \
    make install && \
    ldconfig && \
    cd /root && \
    rm -rf Pangolin

# Clone and build ORB-SLAM3
RUN git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git && \
    cd ORB_SLAM3 && \
    chmod +x build.sh && \
    sed -i 's/make -j$(nproc)/make -j1/g; s/make -j `nproc`/make -j1/g' build.sh && \
    ./build.sh

# Set up environment variables
ENV ORB_SLAM3_ROOT=/root/ORB_SLAM3
ENV PATH="${ORB_SLAM3_ROOT}/Examples/Monocular:${ORB_SLAM3_ROOT}/Examples/Monocular-Inertial:${ORB_SLAM3_ROOT}/Examples/Stereo:${ORB_SLAM3_ROOT}/Examples/Stereo-Inertial:${PATH}"
ENV LD_LIBRARY_PATH="${ORB_SLAM3_ROOT}/lib:${LD_LIBRARY_PATH}"

# Enable software OpenGL rendering for X11 forwarding
ENV LIBGL_ALWAYS_INDIRECT=1
ENV LIBGL_ALWAYS_SOFTWARE=1

# Install V4L utils for camera debugging and Mesa for software OpenGL rendering
RUN apt-get update && apt-get install -y \
    v4l-utils \
    ffmpeg \
    libgl1-mesa-dri \
    libgl1-mesa-glx \
    mesa-utils \
    libglu1-mesa \
    x11-apps \
    xvfb \
    libegl1-mesa \
    libgles2-mesa \
    libglvnd0 \
    libglx0 \
    libglapi-mesa \
    libosmesa6 \
    && rm -rf /var/lib/apt/lists/*

# Create wrapper script for running ORB-SLAM3 with software OpenGL
RUN echo '#!/bin/bash\n\
export LIBGL_ALWAYS_SOFTWARE=1\n\
export GALLIUM_DRIVER=llvmpipe\n\
export MESA_GL_VERSION_OVERRIDE=3.3\n\
export MESA_GLSL_VERSION_OVERRIDE=330\n\
exec xvfb-run --server-args="-screen 0 1024x768x24 +extension GLX +render -noreset" "$@"\n\
' > /usr/local/bin/orbslam-run && chmod +x /usr/local/bin/orbslam-run

# Create directories for calibration and workspace
RUN mkdir -p /root/ORB_SLAM3/camera_calibration
RUN mkdir -p /workspace
RUN mkdir -p /scripts

# Copy all setup scripts
COPY scripts/disable_viewer.sh /scripts/disable_viewer.sh
COPY scripts/patch_orbslam_realtime.sh /scripts/patch_orbslam_realtime.sh
COPY scripts/patch_orbslam_mi.sh /scripts/patch_orbslam_mi.sh
COPY scripts/patch_orbslam_shutdown.sh /scripts/patch_orbslam_shutdown.sh
COPY scripts/patch_sophus_nan.sh /scripts/patch_sophus_nan.sh
COPY scripts/process-video.sh /scripts/process-video.sh
COPY scripts/test-orbslam.sh /root/test-orbslam.sh
RUN chmod +x /scripts/*.sh /root/test-orbslam.sh

# Apply patches to ORB-SLAM3 (modify source code only, skip individual rebuilds)
ENV SKIP_REBUILD=1

# 1. Disable Pangolin viewer in mono_tum (fixes headless/X11 issues)
RUN echo "Patching: Disabling mono_tum viewer..." && \
    cd /root/ORB_SLAM3/Examples/Monocular && \
    if [ ! -f "mono_tum.cc.original" ]; then cp mono_tum.cc mono_tum.cc.original; fi && \
    sed -i 's/System::MONOCULAR,true);/System::MONOCULAR,false);/g' mono_tum.cc && \
    sed -i 's/System::MONOCULAR, true);/System::MONOCULAR, false);/g' mono_tum.cc && \
    echo "✓ mono_tum viewer disabled"

# 2. Patch mono_tum for full trajectory output
RUN /scripts/patch_orbslam_realtime.sh

# 3. Patch mono_inertial_euroc: disable viewer + real-time poses + map output
RUN /scripts/patch_orbslam_mi.sh

# 4. Patch Shutdown() to wait for threads before atlas save
RUN /scripts/patch_orbslam_shutdown.sh

# 5. Patch Sophus SO3::expAndTheta() to prevent NaN crash during bundle adjustment
RUN /scripts/patch_sophus_nan.sh

# Rebuild ORB-SLAM3 once with all patches applied
# NOTE: -j1 to avoid OOM on memory-constrained VMs (template-heavy C++ build)
RUN echo "Rebuilding ORB-SLAM3 with all patches..." && \
    cd /root/ORB_SLAM3/build && \
    rm -f ../Examples/Monocular/mono_tum ../Examples/Monocular/mono_euroc \
          ../Examples/Monocular-Inertial/mono_inertial_euroc && \
    make -j1 && \
    echo "✓ ORB-SLAM3 rebuilt with:" && \
    echo "  - mono_tum: viewer disabled, full output, real-time poses" && \
    echo "  - mono_inertial_euroc: viewer disabled, real-time poses, map output" && \
    echo "  - Sophus NaN guard patch applied"

# Copy Python binding files
COPY python_binding /root/python_binding

# Build Python bindings
RUN echo "Building ORB-SLAM3 Python bindings..." && \
    cd /root/python_binding && \
    mkdir -p build && cd build && \
    cmake .. && \
    make -j1 && \
    make install && \
    ldconfig && \
    echo "✓ Python bindings installed successfully"

# Install Python packages for scripts
RUN pip3 install --no-cache-dir opencv-python-headless numpy scipy

# Test import
RUN python3 -c "import orbslam3; print('✓ orbslam3 module imported successfully')" && \
    python3 -c "import cv2; print('✓ cv2 imported successfully')"

# Set working directory
WORKDIR /workspace

# Default command
CMD ["/bin/bash"]
