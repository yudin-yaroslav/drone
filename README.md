# Drone

Raspberry Pi-based drone software written in C++.

## Dependencies

- Eigen3
- OpenCV
- fmt
- libgpiod
- i2c-tools
- RF24
- vtk
- hdf5
- PiPCA9685
- pybind11

## Install, Compile and Run

```bash
sudo pacman -S cmake gcc eigen opencv fmt libgpiod i2c-tools vtk hdf5 pybind11
yay -S rf24

git clone https://github.com/barulicm/PiPCA9685.git
cd PiPCA9685

cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build

sudo cmake --install build

cd ../

git clone https://github.com/yudin-yaroslav/drone.git
cd drone
```

```bash
cmake -B build -S .
cmake --build build -j$(nproc)
```

```bash
./build/main
```
