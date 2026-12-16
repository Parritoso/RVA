# Robotics Challenge - Docker Environment and Execution

This repository contains the configuration and code required to run the simulation and evaluation environment for the **Robotics Challenge** using Docker and ROS 2.

## Prerequisites

* **Docker**: Must be installed on your system. You can follow the [official Docker Engine installation guide for Ubuntu](https://docs.docker.com/engine/install/ubuntu/).
* **NVIDIA Container Toolkit** *(Optional - Only required if using the NVIDIA GPU accelerated version)*:
  * If you are running the container in `gpu` mode, make sure to follow the [official NVIDIA Container Toolkit installation guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
  * If you are using the `generic` version (without a dedicated NVIDIA GPU), you **do not** need to install this component.

## Installation and Execution Guide

In the following commands, replace `[generic/gpu]` with either `generic` or `gpu` depending on your system configuration.

### 1. Build the Docker Image

From the root of the repository, run the following command to build the corresponding image:

* **Generic Option (CPU):**
  ```bash
  docker build -t rva_container_generic -f Dockerfile.generic .
  ```

* **NVIDIA GPU Option:**
  ```bash
  docker build -t rva_container_gpu -f Dockerfile.gpu .
  ```

### 2. Start the Container (Terminal 1)

Run the corresponding startup script to launch the container and access its main terminal:

* **Generic Option:**
  ```bash
  ./run_container.generic.bash
  ```

* **NVIDIA GPU Option:**
  ```bash
  ./run_container.gpu.bash
  ```

### 3. Open a Second Terminal in the Container (Terminal 2)

Open a new window or tab in your local terminal and attach to the running container:

* **Generic Option:**
  ```bash
  docker exec -it rva_container_generic bash
  ```

* **NVIDIA GPU Option:**
  ```bash
  docker exec -it rva_container_gpu bash
  ```

### 4. Build the Workspace (Terminal 1 or Terminal 2)

Inside **either of the two container terminals**, build the ROS 2 packages:

```bash
colcon build --symlink-install
```

### 5. Source the ROS 2 Environment (Terminal 1 and Terminal 2)

Once the build finishes, run the following command in **both terminals** to load the project environment variables:

```bash
source install/local_setup.bash
```

### 6. Launch the Environment and Evaluation

Finally, run each launch file in its corresponding terminal:

* **In Terminal 1** (Main challenge environment):
  ```bash
  ros2 launch robotics_challenge robotics_challenge.launch.py
  ```

* **In Terminal 2** (Evaluation system):
  ```bash
  ros2 launch robotics_challenge evaluation.launch.py
  ```