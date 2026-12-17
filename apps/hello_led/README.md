# BeagleBone Blue LED test

This minimal application verifies the native C++ compiler, CMake, Ninja,
`librobotcontrol`, and access to the BeagleBone Blue's green LED. It does not
initialize or command a motor.

From the repository root on the BeagleBone:

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
CMAKE_BUILD_PARALLEL_LEVEL=1 cmake --build build
sudo ./build/apps/hello_led/hello_led
```

The single-job build is intentional: the reproduced Blue has approximately
512 MiB RAM and no swap, so a clean parallel C++ build can exhaust memory.

The program prints a greeting, blinks the green LED five times, leaves it off,
and exits.
