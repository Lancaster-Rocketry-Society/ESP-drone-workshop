# XW Micro Drones: Student Notebooks

Step-by-step notebooks for getting the ESP32 micro drones flying, then flying them with Python. Written for students with no coding experience.

| File | What it is |
| --- | --- |
| `01_Setup_and_First_Flight.ipynb` | Put the flight code on a drone, set it up and fly it from a phone. No coding |
| `02_Python_Flying_Project.ipynb` | Learn some Python, fly a pretend drone, then fly the real drone with your own code |
| `xwdrone.py` | The helper that talks to the drone. Keep it in the same folder as the notebooks |

## For students: getting started

1. Click the green **Code** button on this page, then **Download ZIP**.
2. Find the ZIP in Downloads, right-click it, choose **Extract All**, and put the folder in **Documents**.
3. Open **AppsAnywhere** from the Start menu, search for **Jupyter Notebook** and click **Launch**. A web browser opens showing your files.
4. Click into **Documents**, then the `ESP-drone-workshop-main` folder (there may be a second one inside with the same name).
5. Open **`01_Setup_and_First_Flight.ipynb`** to start, or **`02_Python_Flying_Project.ipynb`** if your drone already flies.

**Which computer?** Part 1 needs a computer with a USB port for the drone. The Python project's practice section works on any university PC. Flying the **real** drone from Python needs a **laptop with Wi-Fi**, because the laptop joins the drone's own Wi-Fi network and most desktop PCs have no Wi-Fi.

## For organisers

### Putting this on GitHub

1. Sign in at [github.com](https://github.com) (a society account works well, so it outlives any one committee).
2. Click **+** at the top right, then **New repository**. Name it `ESP-drone-workshop`, set it to **Public**, leave "Add a README" unticked, and click **Create repository**.
3. On the empty repository page, click **uploading an existing file**. Drag in all four files (`README.md`, `xwdrone.py` and both notebooks) and click **Commit changes**.
4. Give students the link: `https://github.com/Lancaster-Rocketry-Society/ESP-drone-workshop`.

GitHub is optional. Sharing the same four files as one ZIP on Moodle, Teams or OneDrive works just as well, as long as they stay together in one folder.

### Before the first session

1. **Test on one real drone.** `xwdrone.py` was tested against a copy of the firmware's message handling, but not on hardware. With propellers off, run Part 4.3 and 4.4 of notebook 02 (`drone.check()` and `drone.spin_test(3)`). The propellers should spin slowly for 3 seconds and stop.
2. **Check AppsAnywhere has Jupyter Notebook and Arduino IDE** on the machines students will use.
3. **Consider uploading the flight code to every drone yourself** in advance. University PCs often wipe Arduino IDE's ESP32 add-on at logout, which makes Steps 1 to 4 slow to repeat. Students can then start at Step 5 or Step 8.
4. **Arrange laptops with Wi-Fi** for the real-drone part of the Python project.

### Things to know

**No internet while connected.** A laptop joined to a drone's Wi-Fi has no internet. Jupyter keeps working, but students must download everything first.

**One controller at a time.** If a phone has the controller page open, it and the laptop fight over the sticks. Close the phone page before flying from Python.

**Built-in safety limits.** `xwdrone.py` caps throttle at 70%, caps tilt and turn at 50, and lands the drone after 30 seconds of flight. Pressing Jupyter's **■ Stop** (Kernel → Interrupt) cuts the motors immediately. Change limits only deliberately, for example `Drone(max_throttle=80)`.

**If the laptop dies mid-flight**, the drone's own failsafe slows its motors after 8 seconds without messages and brings it down. Keep flights low and short.

**Firmware.** Written for the XW-Drone firmware from [EduardoGomezTics/Guia_Dron_IoT](https://github.com/EduardoGomezTics/Guia_Dron_IoT). `xwdrone.py` sends the same JSON messages to `http://192.168.4.1:8080/web_rc` as that firmware's phone controller page. If the firmware's web controller changes, this file may need updating.
