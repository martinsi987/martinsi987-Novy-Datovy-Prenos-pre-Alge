# Prompt: ALGE Timing — BLE Mobile App (Flutter)

## Task
Create a complete Flutter mobile application (iOS + Android) for controlling a wireless
sports timing box (ESP32-S3) via Bluetooth Low Energy (BLE).

---

## BLE Connection

**Device advertised name:** `SCM-Timing`

**Service:** Nordic UART Service (NUS)
- Service UUID:  `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`
- RX Char UUID:  `6E400002-B5A3-F393-E0A9-E50E24DCCA9E`  (app WRITES here → ESP32)
- TX Char UUID:  `6E400003-B5A3-F393-E0A9-E50E24DCCA9E`  (app SUBSCRIBES for NOTIFY ← ESP32)

All messages are UTF-8 strings terminated with `\n`.

---

## BLE Protocol

### App → ESP32 (write to RX char)
| Command      | Description                                          |
|--------------|------------------------------------------------------|
| `N:42\n`     | Set current bib number to 42                         |
| `N+\n`       | Increment bib number by 1                            |
| `N-\n`       | Decrement bib number by 1                            |
| `AI:1\n`     | Enable auto-increment (after each start impulse)     |
| `AI:0\n`     | Disable auto-increment                               |
| `MODE?\n`    | Query device mode                                    |
| `BATT?\n`    | Query battery level                                  |
| `ROLE:S\n`   | Set device to START mode                             |
| `ROLE:F\n`   | Set device to FINISH mode                            |
| `ROLE:I\n`   | Set device to INTERMEDIATE mode                      |

### ESP32 → App (subscribe to TX char notifications)
| Message              | Description                                         |
|----------------------|-----------------------------------------------------|
| `MODE:START\n`       | Device is in START mode                             |
| `MODE:FINISH\n`      | Device is in FINISH mode                            |
| `MODE:INTER\n`       | Device is in INTERMEDIATE mode                      |
| `ACK:N:42\n`         | Confirmed: bib number is now 42                     |
| `ACK:AI:1\n`         | Confirmed: auto-increment ON                        |
| `ERR:NOT_START_MODE\n` | Error: bib control only allowed in START mode     |
| `BATT:87\n`          | Battery level 87%                                   |
| `EVT:c0:10:23:45,1234:0042\n` | Timing event: channel, time (HH:MM:SS,zhtq), bib |

---

## App Screens & UI

### 1. Scan Screen
- Title: "ALGE Timing"
- Button "Scan for devices" → starts BLE scan, lists found devices by name
- Tap device → connect → navigate to Main Screen
- Show connection status indicator

### 2. Main Screen (after connect)

**Header bar:**
- Device name + connection status dot (green = connected, red = disconnected)
- Battery icon with percentage (updated from BATT notifications)
- Settings icon (top right)

**Mode banner** (below header):
- Coloured pill badge: 🟢 START / 🔴 FINISH / 🔵 INTER
- Received from ESP32 on connect via `MODE:xxx` notification

**Bib Number Panel** (large, centre):
- Giant display of current bib number: e.g. **0042**
- Shown in a prominent card with coloured border matching mode
- Visible ONLY when device mode = START, otherwise hidden/greyed

**Numpad** (visible only in START mode):
```
 [ 7 ] [ 8 ] [ 9 ]
 [ 4 ] [ 5 ] [ 6 ]
 [ 1 ] [ 2 ] [ 3 ]
 [ ⌫ ] [ 0 ] [ ✓ ]
 [  −  ]    [  +  ]
```
- Typing digits builds the number (max 4 digits)
- ✓ confirms → sends `N:xxxx\n` → waits for `ACK:N:xxxx\n`
- ⌫ backspace
- − / + send `N-\n` / `N+\n` directly (no confirm needed)
- Bib display updates immediately on ACK

**Auto-increment toggle:**
- Switch "Auto +1 after start" → sends `AI:1\n` or `AI:0\n`
- Default: ON

**Event Log** (scrollable list at bottom, all modes):
- Shows last 20 timing events received via `EVT:` notifications
- Each row: `c0  10:23:45,1234  #0042`
- Newest at top
- Colour coded by channel: c0=green, c1=red, c2/c3=blue

### 3. Settings Screen
- **Device Role selector**: START / FINISH / INTER → sends `ROLE:S/F/I\n`
- **Start List manager** (START mode only):
  - Import CSV: columns `bib,name,team`
  - Preview list (sortable by bib)
  - "Load to device" — sets nextBibNum to first bib in list
  - Auto-advance through list on each ACK from ESP32
- **Auto-increment toggle** (duplicate from main for convenience)
- **Disconnect** button

---

## Start List Feature (important)

The app stores a start list locally (CSV or manual entry):
```
42, Novák Ján, SKI KLUB BA
43, Horváth Peter, TJ TATRAN
44, Sloboda Milan, LK JASNÁ
```

When a start list is loaded:
- The bib number field shows the current athlete's name + bib
- After each confirmed start (ACK:N received + EVT:c0 received), automatically
  advance to next athlete in the list and pre-fill the bib number
- User taps ✓ to send the next number (or auto-sends if autoIncrement is ON)

---

## Tech Stack

- **Framework:** Flutter (latest stable)
- **BLE library:** `flutter_blue_plus` (pub.dev)
- **State management:** Riverpod (or Provider)
- **CSV parsing:** `csv` package
- **File picker:** `file_picker` package
- **Persistence:** `shared_preferences` (last bib, settings) + `hive` (start list)
- **Min SDK:** Android 8.0 (API 26), iOS 13

---

## Permissions required

**Android** (`AndroidManifest.xml`):
```xml
<uses-permission android:name="android.permission.BLUETOOTH_SCAN" />
<uses-permission android:name="android.permission.BLUETOOTH_CONNECT" />
<uses-permission android:name="android.permission.ACCESS_FINE_LOCATION" />
```

**iOS** (`Info.plist`):
```xml
<key>NSBluetoothAlwaysUsageDescription</key>
<string>Used to connect to the timing box</string>
```

---

## UX Requirements

- App must work with screen locked (keep BLE alive in background)
- Reconnect automatically if BLE drops
- Large touch targets on numpad (minimum 64×64 dp) — usable with gloves
- High contrast UI — readable in bright sunlight
- No internet required — fully offline
- Portrait orientation only

---

## Notes

- The ESP32 only allows bib number changes in START mode (it will reply ERR:NOT_START_MODE)
- The decimal separator in EVT time is a comma, not a period (ALGE Timy2 protocol)
- BLE MTU is typically 23 bytes; NUS messages are short (<30 chars) so no fragmentation needed
- When the app first connects, the ESP32 sends MODE and current bib (ACK:N:x) automatically
