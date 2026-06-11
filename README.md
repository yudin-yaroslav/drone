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

## Install, Compile and Run

```bash
sudo pacman -S cmake gcc eigen opencv fmt libgpiod i2c-tools vtk hdf5
yay -S rf24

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
