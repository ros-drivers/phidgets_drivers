Phidgets API
============

Overview
--------

The `phidgets_api` package provides C++ wrapper classes around the
Phidgets libphidget22 C API.  It contains no ROS nodes itself; the
drivers in the other packages of this repository use these classes to
talk to the devices.  The C library is downloaded and built by the
sibling `libphidget22` package in this repository.

Each device family has its own class; there is no common base class or
inheritance hierarchy.  The single-device classes are `Accelerometer`,
`Gyroscope`, `Magnetometer`, `Spatial`, `Temperature`, `Humidity`, `IR`,
`AnalogInput`, `AnalogOutput`, `DigitalInput`, `DigitalOutput`,
`CurrentInput`, `Motor`, and `Encoder`.  The aggregate classes present a
single object for several channels of the same kind: `AnalogInputs`,
`AnalogOutputs`, `DigitalInputs`, `DigitalOutputs`, `CurrentInputs`,
`Motors`, and `Encoders`.  All headers live in `include/phidgets_api/`.

Example
-------

The classes follow a common pattern.  Construct the object with a serial
number, a hub port, an `is_hub_port_device` flag, and one or more
`std::function` callbacks.  The constructor creates the libphidget22
handle, configures the serial number, hub port, and channel, waits for
the device to attach, and registers the callbacks.  Any libphidget22
error throws `phidgets::Phidget22Error`, a `std::exception` subclass
whose `what()` includes the library error description.  The destructor
closes and deletes the handle.

The `Spatial` constructor has the following signature:

    explicit Spatial(int32_t serial_number, int hub_port, bool is_hub_port_device,
                     std::function<void(const double[3], const double[3], const double[3], double)> data_handler,
                     std::function<void(const double[4], double)> algorithm_data_handler,
                     std::function<void()> attach_handler = nullptr,
                     std::function<void()> detach_handler = nullptr);

The data handler receives acceleration, angular rate, and magnetic field
in three axes plus a timestamp; the algorithm handler receives a
quaternion plus a timestamp.

    #include <iostream>

    #include "phidgets_api/phidget22.h"
    #include "phidgets_api/spatial.h"

    int main()
    {
        try
        {
            phidgets::Spatial spatial(
                -1, 0, false,
                [](const double acceleration[3], const double angular_rate[3],
                   const double magnetic_field[3], double timestamp) {
                    std::cout << "acceleration: " << acceleration[0] << ", "
                              << acceleration[1] << ", " << acceleration[2]
                              << " at " << timestamp << std::endl;
                },
                [](const double quaternion[4], double timestamp) {
                    std::cout << "quaternion: " << quaternion[0] << ", "
                              << quaternion[1] << ", " << quaternion[2] << ", "
                              << quaternion[3] << " at " << timestamp
                              << std::endl;
                });

            // Sample at 8 ms intervals and zero (calibrate) the gyroscope.
            spatial.setDataInterval(8);
            spatial.zero();
        }
        catch (const phidgets::Phidget22Error &ex)
        {
            std::cerr << "Phidget error: " << ex.what() << std::endl;
            return 1;
        }

        return 0;
    }

Passing `-1` as the serial number connects to any matching device, and a
`hub_port` of 0 with `is_hub_port_device` set to false means the device
is not behind a VINT hub.  The object must stay alive while callbacks
are expected, since the destructor tears the handle down.

Bug Reports & Feature Requests
------------------------------

We appreciate the time and effort spent submitting bug reports and
feature requests.

Please submit your tickets through
[github](https://github.com/ros-drivers/phidgets_drivers/issues/).
