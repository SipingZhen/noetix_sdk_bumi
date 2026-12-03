# noetix_sdk_bumi
noetix robot Bumi sdk.

### Prebuild environment
* OS  (Ubuntu 22.04 LTS)
* CPU  (aarch64 and x86_64)
* Compiler  (gcc version 11.4.0)

### Environment Setup

Before building or running the SDK, ensure the following dependencies are installed:

- CMake (version 3.3 or higher)
- GCC (version 11.4.0)
- Make

You can install the required packages on Ubuntu 22.04 with:

```bash
apt-get update
apt-get install -y cmake g++ build-essential libyaml-cpp-dev libeigen3-dev libboost-all-dev libfmt-dev pybind11-dev
```

### Build examples

To build the examples inside this repository:

```bash
./build.sh
```

### PartyMimic

In `example_policy`, press `LB+Y` from WALK to play the selected motion; pressing `LB+Y` during playback is ignored. Press `LB+X` during playback to stop the motion and switch back to WALK. Press `B` to cycle through the [motion playlist](policy/partymimic/motions/playlist.yaml). The simulator uses the same controls.

### MuJoCo simulation

Run the Bumi controller in MuJoCo with a viewer or in a headless test. [Simulation setup and controls](simulation/README.md)

### Notice
For more reference information, please go to [Bumi Document Center](https://web.noetixrobotics.com/docs/).
