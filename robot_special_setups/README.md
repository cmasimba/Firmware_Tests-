# Robot Axis Daq Torque Control

This test setup includes two motors which are coupled to each other through a torque sensor.
One of the motors is acting as a load (load motor), and the other one is the motor under test (test motor).
Mechanical torque is measured by using a torque sensor.
Test motor phase currents are measured through 3 external current transducers.
DC link current of the test Drive is also measured through an external current transducer.
All analogue outputs (current signals and torque signal) are connected to a data acquisition board.
The PC is communicating with Motion master through ethercat communication, and also it is communicating with data acquisition unit

# Robot: Robot Axis + DAQ Tests

This robot contains a single EtherCAT network which composed of:

1. A SOMANET Servo Node
2. At least one encoder
3. DAQ device (Labjack) connected to Oblac box via USB
4. USB programmable Power supply

## Requirements

All axes in the chain must be pre-configured to properly drive a motor without further configuration effort. The tests that run here assume that the object dictionary contains the optimal or near-optimal values for the axis.

Tests executed on this chain may choose to execute the same actions on all axes, so all axes should be able to execute all the basic functionality for motion control.

A Labjack T7 is used as the DAQ device and the tests should follow the connection diagrams already used and should ensure that the different tests being run do not have conflicting connections to the labjack.

## <u>Using the DAQ - LabJack T7</u>

To run the PyTests that involve the DAQ locally on your machine, follow these steps:

- Connect the LabJack to your local machine or to the LAN via ETHERNET so that it will be discoverable by your local machine.

- Install the `somanet-test-suite` which provides a python wrapper for the LabJack LJM Library.

    ```bash
    $ pip install git+https://github.com/synapticon/somanet_test_suite.git@master
    ```

- Download the installer for the LJM library and the Kipling device manager application from [this link](https://labjack.com/support/software/installers/ljm).
- At the time of writing, the 64-bit installer for Linux is a file named `labjack_ljm_software_2019_02_14_i386_release.tar.gz`.
- Extract the package and run the  script named `labjack_ljm_installer.run`

    ```bash
    $ tar -zvxf labjack_ljm_software_2019_07_16_x86_64.tar.gz
    $ cd labjack_ljm_software_2019_07_16_x86_64
    $ sudo ./labjack_ljm_installer.run
    ```

- It installs the following tools:
  - _Kipling_
  - _LJM Library_
  - _LJM Constants_

- Usually, multiple LabJacks are connected to the LAN and are hence discoverable by your local machine. Therefore, specify the identifier (`id`) when initializing the DAQ to identify and access the correct LabJack device. The ID can be either the serial number of your LabJack device or it's IP address. Serial numbers are usually found on the sticker underneath your LabJack DAQ. You can change the following in `sw_applications/app_motion_drive/test/pytest/utilities.py` to do so:

    ```python
    LJM_ID = ''  # Provide the serial number written under the LabJack device or the IP address of the DAQ

    # LJM_ID = '470020991'  # Example
    ```

- To double check in case of any connection errors, one can use the _Kipling_ tool from LabJack, which provides a GUI for testing the connection and managing the LabJack devices connected to your local machine. If you already do not see the _Kipling_ tool in the list of installed applications, open a terminal and type `labjack-kipling` to run the tool.

### <u>Additional Troubleshooting for Labjack Kipling</u>

- Running the command labjack_kipling may give the following error:

  ```bash
  /usr/local/bin/labjack_kipling: 10: /usr/local/bin/labjack_kipling: Syntax error: "fi" unexpected
  ```

- In this case, you need to open `/usr/local/bin/labjack_kipling` and can uncomment line 9 (`echo 'Waiting for Kipling to shut down'`).

- Ubuntu 18.04 requires a few additional commands to be run before the application will work. **If Kipling won't start**, try starting it using the command below to get additional debugging information:

  ```bash
  $ /opt/labjack_kipling/Kipling
  ```

- You may need to install `libgconf` by running the command below according to this [GitHub issue](https://github.com/balena-io/etcher/issues/2191):

  ```bash
  $ sudo apt -y install libgconf2-4
  ```

- On Ubuntu 20.04:

  ```bash
  $ sudo apt install -y libgconf2-dev
  ```

- There is also a font issue related to [libfreetype](https://stackoverflow.com/questions/50114376/ubuntu-18-04-lts-font-not-rendering-properly?rq=1). There is another [GitHub issue here](https://github.com/Guake/guake/issues/1341). To fix them, run the commands:

  ```bash
  sudo add-apt-repository "deb http://us.archive.ubuntu.com/ubuntu/ artful-updates main"
  sudo apt-get update
  sudo apt-get install libfreetype6=2.8-0.2ubuntu2.1
  sudo apt-mark hold libfreetype6
  ```

- Additionally, if there is an issue loading the `canberra-gtk-module`, which is an optional fix. To fix it, run the command:

  ```bash
  $ sudo apt install libcanberra-gtk0 libcanberra-gtk-module
  ```

- If everything is set-up correctly, you should now be able to run the PyTests normally.
