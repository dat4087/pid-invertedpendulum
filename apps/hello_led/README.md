# BeagleBone Blue LED test

This minimal application verifies the native C++ compiler, CMake, Ninja,
`librobotcontrol`, and access to the BeagleBone Blue's green LED. It does not
initialize or command a motor.

From the repository root on the BeagleBone:

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build
sudo ./build/apps/hello_led/hello_led
```

The program prints a greeting, blinks the green LED five times, leaves it off,
and exits.
