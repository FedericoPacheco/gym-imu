# Setup

OS: Linux (tested on Ubuntu 24.04/26.04)

Open the [project workspace](../.vscode/gym-imu.code-workspace) in VS Code.

## Firmware

### Automated

Run:

```bash
./device/install-firmware.sh
```

Pass `--build-only` to build without uploading.

If the VS Code CLI is unavailable, install the extensions manually.
If the script reports that you were added to the `dialout` group, log out and back in, then rerun it.
If something else fails, perform a manual installation as described below.

Note: script generated with AI.

### Manual

1. Install python:

    1.1. Check version:

    ```bash
    python3 --version
    ```

    1.2. Install it if not present:

    ```bash
    sudo apt install python3
    ```

    1.3. Install other dependencies:

    ```bash
    sudo apt install python3-setuptools
    sudo apt install python3-venv
    ```

2. Install PlatformIO IDE:
    2.1. Install VSCode extension: PlatformIO IDE
    2.2. Install PlatformIO Core:

    ```bash
    curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core-installer/master/get-platformio.py -o get-platformio.py
    python3 get-platformio.py
    ```

    2.3. Add PlatformIO to PATH:

    ```bash
    echo 'export PATH=$HOME/.platformio/penv/bin:$PATH' >> ~/.bashrc
    source ~/.bashrc
    ```

    2.4. Verify installation:

    ```bash
    platformio --version
    ```

    2.5. Install the pinned device dependencies from the `device` directory:

    ```bash
    cd device
    pio pkg install -e device
    ```

    2.6. Grant access to the serial port:

    ```bash
    sudo usermod -a -G dialout $USER
    ```

    2.7. Install udev rules:

    ```bash
    curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules | sudo tee /etc/udev/rules.d/99-platformio-udev.rules
    sudo service udev restart
    ```

    2.8. Install code coverage tool, make script executable, and install VS Code "open in browser" extension to open html report:

    ```bash
    sudo apt install lcov
    chmod +x gen-lcov-report.sh
    ```

3. Install C++ tools (formatter, static analysis, make):

    3.1. Install the VSCode extensions:
        - C/C++ Extension Pack (C/C++, Themes, CMake Tools)
        - Clangd

    3.2. Install libraries:

    ```bash
    sudo apt install clang clangd clang-tidy
    clang --version
    clangd --version
    clang-tidy --version
    ```

    Note: couldn't make clangd refactors work :(

4. Install external dependencies not available in PlatformIO:

    ```bash
        cd device/components
        git clone https://github.com/FedericoPacheco/esp32-MPU-driver MPU
        git clone https://github.com/FedericoPacheco/esp32-I2Cbus I2Cbus
        git clone https://github.com/espressif/esp-dsp.git ESP-DSP
    ```

5. Install PulseView logic analyzer software for Saleae 24Mhz 8 channel clone:

    ```bash
    sudo apt install sigrok
    ```

6. Flash device with firmware: open PlatformIO > device > General:
     - Build
     - Upload / Upload and Monitor

## Enclosure (optional)

1. Install OpenSCAD:

    ```bash
        snap install openscad-nightly
    ```

2. Install the BOSL2 library (tools, shapes, and helpers to make OpenScad easier to use): <https://github.com/BelfrySCAD/BOSL2/?tab=readme-ov-file#installation>

3. Install NopSCADlib (parts for 3D printers and enclosures for electronics): <https://github.com/nophead/NopSCADlib/blob/master/docs/usage.md#installation>

4. Install VS Code Extension: OpenSCAD Language Support

5. Inside OpenSCAD, check "Design" > "Automatic Reload and Preview"

## Signal processing

### Automated

Run:

```bash
./signal/install-signal.sh
source signal/venv/bin/activate
```

If the VS Code CLI is unavailable, install the extensions manually.
If something else fails, perform a manual installation as described below.

Note: script generated with AI.

### Manual

1. Create and activate virtual environment:

    ```bash
    python3 -m venv venv
    source venv/bin/activate    # Linux
    .\venv\Scripts\activate.ps1 # Windows
    ```
2. Install dependencies:

    ```bash
    pip install -r requirements.txt
    ```

    This also installs the local `signal-utils` package in editable mode.

3. Install extensions:
    - Black Formatter by Microsoft
    - Jupyter by Microsoft
    - Edit CSV by janisdd

4. In case the virtual environment doesn't show for selection on Jupyter, do:
    
    ```bash
    python -m ipykernel install --user --name=gym-imu-venv --display-name "gym-imu venv"
    ```
    Reload the window or restart VS Code.
