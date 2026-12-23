# Matrix Beam for Euro Truck Simulator 2

A matrix high beam for the **Scania S**. Keep the high beam on at night: every vehicle ahead gets a dark box cut out of your light, so you see the road and nobody is dazzled.

> **This needs [ETS2LA](https://github.com/ETS2LA/ETS2LA) to be installed. You do not have to use its self-driving.**
> ETS2LA is only the gateway here: it knows where the other vehicles and roads are, and Matrix Beam reads that from it. You can leave steering, cruise control and every other assist off and drive the whole time yourself.

This is an independent, third-party project. It is not made, endorsed or supported by the ETS2LA team or SCS Software. Please report problems [here](../../issues), not to them.

**Status: beta.** Earlier builds have been driven by one person on one PC. Version 0.4.0 itself has passed its offline tests but **has not been run in the game yet**: how it loads the headlight shader is new. If the game does not start or looks wrong, delete `matrix_standalone.dll` from the game's `plugins` folder and everything is as before. Single player only: do not use it with TruckersMP.

## What it does

- **Matrix high beam.** A dark box follows each vehicle ahead, in your lane or oncoming.
- **Trees, walls and hills stay lit.** A box only darkens what is as far away as its vehicle, or further.
- **Cornering light.** The high beam reaches into the bend as you turn.
- **Map rule.** Cars on roads that don't join yours, such as a parallel motorway, get no box.
- **Settings page** inside ETS2LA. Changes work within a second, also while driving.

## What you need

| | |
|---|---|
| Game | Euro Truck Simulator 2 **1.62**, on Windows, 64-bit |
| Truck | **Scania S** (the 2016 model), standard or LED headlights |
| ETS2LA | Made with **2026.11.5309**. The code it relies on is the same in 2026.12.5322, but that version has not been driven. |

On any other truck your high beam stays as the game made it, and **blinks three times** when you switch it on. That is the "wrong truck" signal, not a fault.

## Install

No programming needed. It is four files in three folders and takes about ten minutes.

### 1. Install ETS2LA

Follow ETS2LA's own instructions: **[download and install ETS2LA](https://github.com/ETS2LA/ETS2LA/releases/latest)** (scroll down to "Downloads"). If something goes wrong there, their [FAQ](https://ets2la.com/#/help/faq) and [Discord](https://ets2la.com/discord) can help.

Start ETS2LA once and let it set up your game. You can skip everything about self-driving. Then **close ETS2LA and the game**.

### 2. Download Matrix Beam

1. Open the [releases page](../../releases) and download `MatrixBeam-0.4.0.zip`.
2. Right-click the zip, choose **Properties**, tick **Unblock** if it is there, and press **OK**.
3. Right-click the zip and choose **Extract All**.

You now have three numbered folders.

### 3. Copy the game plugin

1. In Steam, right-click **Euro Truck Simulator 2**, then **Manage**, then **Browse local files**.
2. Open `bin`, then `win_x64`, then `plugins`.
3. Check that `ets2la_plugin.dll` is in there. If it is not, ETS2LA has not set up your game yet: go back to step 1.
4. Copy `matrix_standalone.dll` from the folder **1-game-plugin** into `plugins`.

### 4. Copy the two mods

1. Open your **Documents** folder, then `Euro Truck Simulator 2`, then `mod`. If there is no `mod` folder, create it.
2. Copy both `.scs` files from the folder **2-mods** into it. Do not unzip them.

### 5. Copy the ETS2LA plugin

1. Press `Windows key + R`, paste this line and press Enter:

   ```
   %LOCALAPPDATA%\ETS2LA\current\Plugins
   ```

2. Copy `MatrixBeam.dll` from the folder **3-ets2la-plugin** into the folder that opens. Put it next to the other plugins, not inside one of their folders.

### 6. Switch everything on

1. Start ETS2LA. In its plugin list, enable **Matrix Beam**. You do not need to enable any driving plugin.
2. Start the game. It asks once whether to allow "advanced SDK features": press **OK**.
3. In the game's **Mod Manager**, enable these two:
   - **Matrix Beam: high-beam mask**
   - **Matrix Beam: Scania S lamp aim**

   If you use a lighting mod, keep these two **above** it in the list.
4. Load your profile, get into a Scania S and turn on the high beam at night.

### Is it working?

- In ETS2LA, open the **Adjustments** page of Matrix Beam. It should say your truck is supported.
- Drive behind or towards another vehicle at night with the high beam on. The light around that vehicle should go dark, and stay bright everywhere else.

## Good to know

- **Does ETS2LA have to be running?** Its game plugin (`ets2la_plugin.dll`) always has to be installed. The app itself is only needed for the map rule and the settings page. Without the app the boxes still work, but cars on unconnected roads get one too.
- **Extra cab or grille lights:** leave them off. The game may use a different light picture for them, and this has not been tested yet.
- **The low beam changes a little too.** The lamp-aim mod points both headlights the same way, for the low and the high beam. In the stock game they point 7 degrees apart, which would make every box several times wider than the car.
- **After an ETS2LA update** Matrix Beam may be gone from the plugin list. Repeat step 5.
- **After a game update** boxes may show on trees and walls in front of a hidden car until there is a new version of Matrix Beam.

## If something is wrong

| What you see | What to do |
|---|---|
| The high beam blinks three times | The truck is not a Scania S (2016). |
| No dark boxes at all | Check that `ets2la_plugin.dll` and `matrix_standalone.dll` are both in the game's `plugins` folder and that both mods are enabled. |
| Boxes sit beside the cars, or are very wide | The lamp-aim mod is off, or another mod changes the Scania's headlights. Move the lamp-aim mod above it. |
| Matrix Beam is not in ETS2LA's plugin list | `MatrixBeam.dll` is in the wrong folder. Repeat step 5 with ETS2LA closed. |
| The game crashes or looks wrong | Delete `matrix_standalone.dll` from the game's `plugins` folder and report it. |

To report a problem, open an [issue](../../issues) and attach these two files. Press `Windows key + R` and paste `%APPDATA%\ETS2LA` to find them:

- `matrix-beam.log`
- `matrix-beam-plugin.log`

They contain times, your truck's type and position in the game, and the folder your game is installed in, which can include your Windows user name. Have a look before you post them. Say roughly what time it went wrong. Nothing is ever sent by the program itself.

## Remove it

1. Close the game and ETS2LA.
2. Delete `matrix_standalone.dll` from the game's `plugins` folder.
3. Disable the two mods in the Mod Manager, then delete the two `.scs` files.
4. Delete `MatrixBeam.dll` from ETS2LA's `Plugins` folder.
5. If you like, delete the files starting with `matrix-beam` in `%APPDATA%\ETS2LA`. They hold the settings and logs.

## Credits

- **[ETS2LA](https://github.com/ETS2LA/ETS2LA)** by [Tumppi066](https://github.com/Tumppi066) and [contributors](https://github.com/ETS2LA/ETS2LA/graphs/contributors). Matrix Beam would not exist without it. ETS2LA's game plugin supplies the vehicles and the camera, and its app supplies the map and hosts the settings page. If you like this, please [support them](https://github.com/sponsors/Tumppi066). GPL-3.0.
- **[SCS Software](https://scssoft.com)** for Euro Truck Simulator 2 and its telemetry SDK. The two mods and `lowfill.bin` are made from the game's own light pictures and headlight files, which remain © SCS Software.
- **[TruckLib](https://github.com/sk-zk/TruckLib)** by sk-zk, which ETS2LA uses to read the game's map. GPL-2.0.
- **[vkd3d](https://gitlab.winehq.org/wine/vkd3d)** by the Wine project, whose documentation of the DXBC checksum `make_gate.py` follows.

Matrix Beam is by [TheGoldenV](https://github.com/TheGoldenV).

## For developers

- `standalone/` and `beam/`: the game plugin (C++, Direct3D 11). `standalone\build.cmd` builds it; `build.cmd all` builds the tests too.
- `plugin/`: the ETS2LA plugin (C#, .NET 10). `dotnet build plugin\MatrixBeam.csproj -c Release`. It builds against the ETS2LA you have installed.
- `mods/`: the two mods. `python mods\build_mods.py` packs them.

The game plugin contains none of the game's shader code. It reads the headlight shader from the player's own `effect.scs`, checks it by hash and adds its own instructions in memory. When a game update changes that shader, run `standalone\gate\make_gate.py` on the new `effect.scs`. The files it writes next to `gate_data.h` come from your game: they are for the tests on your PC and must not be shared (`.gitignore` leaves them out).

Some tests compare against files taken from the game and are not included, so parts of `test_core`, `test_vis` and `standalone_harness` need those to pass.

## Licence

[GPL-3.0](LICENSE), like ETS2LA, except the parts made from the game's files named under Credits. No warranty: use it at your own risk.
