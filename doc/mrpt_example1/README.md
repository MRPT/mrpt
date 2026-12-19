# mrpt_example1

A minimal user program using MRPT: it composes 2D and 3D poses and points
(`test.cpp`), built with a plain `CMakeLists.txt`.

With MRPT installed (from ROS 2, the Ubuntu PPA, or built from source and
`source install/setup.bash`), build and run it with:

    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build
    ./build/mrpt_example1

See also:
- [Using MRPT in your CMake project](https://docs.mrpt.org/reference/latest/mrpt_from_cmake.html)
- [Your first MRPT 3 program](https://docs.mrpt.org/reference/latest/tutorial-first-program.html)
