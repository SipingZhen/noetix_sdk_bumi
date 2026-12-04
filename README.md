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

In WALK, tap `B` to cycle through the motions and `A` to cycle through the PartyMimic policies. Press `LB+Y` to play the current motion with the selected policy, or `LB+X` during playback to return to WALK. The simulator uses the same controls. [Motion playlist](policy/partymimic/motions/playlist.yaml)

List the ONNX files under `policies` in the order they should cycle. Paths are relative to `policy/partymimic/`. The controller loads the listed models at startup, skips files it cannot load or validate, and selects the first usable model. All models share `policy.yaml`. With an empty list, WALK and motion selection are available. [Policy configuration](policy/partymimic/config.yaml)

### MuJoCo simulation

Run the Bumi controller in MuJoCo with a viewer or in a headless test. [Simulation setup and controls](simulation/README.md)

### Notice
For more reference information, please go to [Bumi Document Center](https://web.noetixrobotics.com/docs/).
