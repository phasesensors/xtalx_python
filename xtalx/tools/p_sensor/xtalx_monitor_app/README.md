# XtalX Monitor

XtalX Monitor plots several XtalX pressure sensors at once: every XTI on
the USB bus, including those with the hi-res firmware (XTIHR), every XHTISS
on a SPIA (USB-to-SPI adapter) and every XHTIS-2 on an MBA (USB-to-Modbus
adapter), picked up as they are plugged in.
It can also record every reading to simple_tsdb databases, on this computer
and off-site.

It runs on macOS.  Start it from a terminal with:

    python3 -m xtalx.tools.p_sensor.xtalx_monitor_app

or build the launcher app below and double-click it.


## The launcher app

Started from a terminal, the monitor is just a Python process, so the menu
bar and the Command-Tab switcher show "python3.13".  The launcher, "XtalX
Monitor.app", makes macOS show the monitor's own name and icon instead.
Build it with the Python that has xtalx installed:

    python3 -m xtalx.make_apps --out ~/Desktop

which builds every xtalx app (only the monitor for now); or just the
monitor:

    python3 -m xtalx.tools.p_sensor.xtalx_monitor_app.make_app --out ~/Desktop

Both also write this guide beside the app, as "XtalX Monitor README.pdf".
Drag the app into /Applications, or anywhere else.  The app records the
path of the Python interpreter that built it (use `--python` to pick
another), and of the xtalx source tree if that interpreter wouldn't find
xtalx by itself, so build it again if either moves.  Upgrading xtalx with
pip doesn't need a new launcher.

To pass options to the app, for example for testing:

    open -a "XtalX Monitor" --args --enable-fake-support --sensors 3


## Recording to simple_tsdb

The monitor records to two simple_tsdb databases on this computer, each of
which can be switched on or off in Settings (Command-comma):

- **Record locally**: a `tsdbserver` on port 4000 that keeps every reading.
- **Reflect off-site**: a `tsdbreflector` on port 4002 that sends every
  reading on to a remote `tsdbserver`, keeping readings locally only while
  the remote server can't be reached.

Each sensor's readings go to the series `sensor_data/xtalx_data/<serial
number>`.  Readings wait in memory while a database can't be reached, and
are written once it can, so nothing is lost if one is down for a while.

### Installing simple_tsdb

Build and install simple_tsdb (https://github.com/tgree/simple_tsdb; see
its BUILDING.txt), so that `tsdbserver`, `tsdbreflector` and `tsdbcli2`
are on the PATH, for example in /usr/local/bin.

### Creating the databases

Both databases (simple_tsdb "roots") live in
`~/.xtalx/xtalx_monitor_app/databases`:

    mkdir -p ~/.xtalx/xtalx_monitor_app/databases
    cd ~/.xtalx/xtalx_monitor_app/databases

Create the local root.  `tsdbcli2 --init-root` creates it and then waits
for commands; create the database and the measurement the monitor records
to, then press Control-D to quit:

    tsdbcli2 --init-root 2M local_stsdb
    create database sensor_data
    create measurement sensor_data/xtalx_data with fields pressure_psi/f64,temp_c/f64,pressure_freq_hz/f64,temp_freq_hz/f64,lores_pressure_psi/f64,lores_temp_c/f64,lores_pressure_freq_hz/f64,lores_temp_freq_hz/f64

The local `tsdbserver` uses port 4000 (and 4001 for its info port) unless
told otherwise, which is what the monitor expects, so it needs no
configuration file.

Then create the reflector's root the same way:

    tsdbcli2 --init-root 2M reflector_stsdb
    create database sensor_data
    create measurement sensor_data/xtalx_data with fields pressure_psi/f64,temp_c/f64,pressure_freq_hz/f64,temp_freq_hz/f64,lores_pressure_psi/f64,lores_temp_c/f64,lores_pressure_freq_hz/f64,lores_temp_freq_hz/f64

and give it a configuration file, `reflector_stsdb/reflector.cfg`, saying
where to send the readings.  It must set the port to 4002, since 4000 and
4001 are the local server's:

    port            4002
    remote_host     <remote server's DNS name>
    remote_port     <remote server's SSL port>
    remote_user     <user on the remote server>
    remote_password <that user's password>

    map sensor_data <database on the remote server>

The remote server needs that user, a database with a measurement of the
same name and fields, and a grant letting the user write to it; see
simple_tsdb's doc/REFLECTOR.txt and doc/ACLS.txt.  The file holds a
password, so make it readable only by you:

    chmod 600 reflector_stsdb/reflector.cfg

If off-site recording isn't wanted, skip the reflector root, and install
only the local daemon below.

Optionally, each root's `config.txt` sets `write_throttle_ns`, the shortest
time between writes on one connection.  A longer throttle means fewer,
larger writes, and less wear on the SSD, at the cost of more readings
waiting in memory and a longer wait when quitting.  We use 10 seconds:

    write_throttle_ns 10000000000

### Running the databases as daemons

The databases must always be running while the monitor records.  xtalx
has macOS start them when you log in, and restart them if they stop, as
launchd agents:

    python3 -m xtalx.daemons install monitor

installs both, after checking that their roots are set up and their ports
don't clash.  Install them one at a time with their names,
`monitor-local` and `monitor-reflector`.  Then:

    python3 -m xtalx.daemons status

shows whether each is installed, running and answering.  Installing a
daemon again restarts it, picking up any change to its configuration
file; `python3 -m xtalx.daemons uninstall monitor` removes them.  The
daemons run the `tsdbserver` and `tsdbreflector` that were on the PATH when
they were installed, so install them again if simple_tsdb moves.

Their output goes to `~/.xtalx/logs/monitor-local.log` and
`~/.xtalx/logs/monitor-reflector.log`.  They log only errors, unless
installed with `--debug`, which logs every write (the logs aren't
rotated, so use it only while looking into a problem).

After a reboot, macOS holds login agents back for about a minute, so the
monitor may show readings waiting for a minute or so before they start
being written.  This is normal.

Settings shows each database's connection and how many readings are
waiting and written for each sensor.


## Using the monitor

The sidebar lists the sensors.  Its check boxes show or hide each sensor's
lines (the box in the header shows or hides them all), and clicking a
sensor shows its details: serial number, firmware, calibration and, for an
XHTISS or an XHTIS-2, the adapter it's on.  For those and for an XTI with
the hi-res firmware it also shows the coefficients of the filters for the
temperature (T) and pressure (P) crystals.  A sensor that can switch its T
and P oscillators off and on, such as an XTI-16, also has check boxes there
to do that, for testing.  A sensor that connects is selected by itself,
unless another was selected in the last 10 seconds or the mouse is over its
details.  Above the list:

- **Show** switches the plots between pressure and temperature (PSI and
  °C) and the sensors' crystal frequencies.  It switches to frequencies by
  itself when a sensor with no calibration connects and is the only one.
- **Follow** sets how much recent time the plots show while following.

The bottom of the window shows the time and value under the mouse.

### Mouse

- **Drag** a plot to pan it.
- **Scroll** over a plot to zoom in and out around the mouse.  Hold Option
  to zoom only vertically, or Shift to zoom only horizontally.

Panning or zooming stops following, so the view stays where you put it
while new readings arrive.  All the plots share one time axis.

### Keys

- **F** or **Home**: follow the newest readings again, fitting each plot's
  vertical axis to what it shows.
- **Space**: snap the plot under the mouse to all of its data, and stop
  following.
- **T**: tare the plot under the mouse, or untare it.  Tared, each line
  starts at 0 at the plot's left edge, so drift is easy to see; the other
  plot keeps showing real values.
- **V**: fit the vertical axis of the plot under the mouse to the data it
  shows, without moving the time span.
- **Command-comma**: Settings (recording, memory and filtering).
- **Command-W**: close the window in front, Settings or the main window;
  closing the main window quits the monitor.

**The keys only reach the plots when the plots have the keyboard focus**,
shown by a blue focus ring around them.  They have it when the window opens.
After using the sidebar (a check box, or the Show or Follow menus) the
focus stays there: Space would then tick or untick a check box instead of
snapping a plot.  Click on the plots first to give them the focus.  Space,
T and V also act on the plot under the mouse pointer, so keep the pointer
over the plot you mean.

When exactly one sensor is shown, its latest values also appear in large
text in the corner of each plot.  "No calibration" means the sensor isn't
calibrated, so it can only give its crystals' frequencies.  "Out of range"
means it gives no value for another reason, such as a crystal that isn't
working.  For a crystal's frequency, a sensor with the hi-res firmware says
which way it is out of range, "Overflow" or "Underflow".  Such readings are
gaps in the plots, and are recorded without the missing values.


## Settings

- **Memory** limits how much memory the sensors' readings may use, shared
  equally among the sensors (by default a quarter of the computer's RAM).
  The newest readings are kept in full detail; older ones are thinned and
  the oldest eventually dropped, so the plots can still show a long
  recording.  The box shows how far back full detail and the whole
  recording reach at the current setting.  This only affects the plots:
  the databases keep every reading.
- **Recording** turns each database on or off, as above.
- **Filtering** discards each sensor's readings for its first few seconds
  after it connects, while it settles.  The large text says "Filtering"
  meanwhile.  **Discard when enabling oscillator power** does the same when
  you switch on one of a sensor's oscillators, but only for the values that
  depend on it: the pressure oscillator's frequency and the pressure, or the
  temperature oscillator's frequency, the temperature and the pressure,
  which is compensated for temperature.

Settings are saved in
`~/Library/Preferences/com.phasesensors.xtalx-monitor.plist`.


## Command-line options

`--help` lists them all.  The ones most often useful:

- `--memory-limit GB` overrides the memory limit in Settings.
- `--no-usb` doesn't look for real sensors.
- `--enable-fake-support` adds simulated sensors for testing, with a panel
  to set the simulated pressure; `--sensors N` starts with N of them and
  `--history SECS` gives each a recording SECS seconds long.  Simulated
  sensors are recorded to the databases like real ones.


## Diagnostics

If the monitor's memory use looks wrong in a long run, send it SIGUSR1 to
write a dump of its state and memory into a new directory under
`~/.xtalx/diagnostics`:

    pkill -USR1 -f -- '-m xtalx.tools.p_sensor.xtalx_monitor_app'

Match the whole module name as shown: SIGUSR1 stops the database daemons,
whose command lines also contain "xtalx_monitor_app".  The diagnostics
module's docstring explains what a dump holds and how to compare two.
