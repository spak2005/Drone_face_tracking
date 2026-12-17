<div align="center">

# Drone Face Tracking

**Closed-loop visual servoing on a DJI Tello.**<br/>
A Haar-cascade face detector closes a PD control loop on the drone's yaw, so the drone turns to keep a face in the centre of its camera.

![Python](https://img.shields.io/badge/Python-3.8+-3776AB?logo=python&logoColor=white) ![OpenCV](https://img.shields.io/badge/OpenCV-Haar_cascade-5C3EE8?logo=opencv&logoColor=white) ![Tello](https://img.shields.io/badge/DJI_Tello-djitellopy-111111) ![Control](https://img.shields.io/badge/control-PD_yaw-ffc542)

<img src="assets/hud.svg" width="760" alt="Animated illustration of the tracking loop: the target face drifts off-centre, the error vector grows, and a yaw command pulls it back to the setpoint"/>

<sub>Illustration of the loop the code runs. The geometry, gains and target-selection rule match the code; the faces are drawn.</sub>

### [▶ Watch it fly](https://www.youtube.com/watch?v=PMmHzvLANDU)

<a href="https://www.youtube.com/watch?v=PMmHzvLANDU"><img src="https://img.youtube.com/vi/PMmHzvLANDU/hqdefault.jpg" width="480" alt="Demo video on YouTube"/></a>

</div>

---

## Overview

| | |
|---|---|
| **Plant** | DJI Tello quadcopter, video and commands over Wi-Fi (UDP) |
| **Sensor** | Onboard camera, downscaled to 360 × 240 for processing |
| **Perception** | OpenCV Viola–Jones Haar cascade (`haarcascade_frontalface_default.xml`) |
| **Target selection** | Largest bounding box by area, a cheap proxy for the nearest face |
| **Controller** | Discrete PD on horizontal pixel error → yaw velocity |
| **Actuation** | `send_rc_control(0, 0, 0, u)` once per frame |
| **Size** | ~60 lines of Python |

## How it works

```mermaid
flowchart LR
    subgraph SENSE["1 · Sense"]
        direction TB
        CAM["Tello camera<br/>video over Wi-Fi"] --> RS["Resize to 360 × 240"]
    end
    subgraph PERCEIVE["2 · Perceive"]
        direction TB
        DET["Grayscale + Haar cascade"] --> SEL["Largest face<br/>centre c<sub>x</sub>, area"]
    end
    subgraph ACT["3 · Act"]
        direction TB
        ERR["e = c<sub>x</sub> − W/2"] --> PD["PD controller, clip ±100"] --> RC["send_rc_control(0, 0, 0, u)"]
    end
    RS --> DET
    SEL --> ERR
    RC -. "drone yaws, scene shifts in frame" .-> CAM
```

Each frame runs the same three steps (`FaceTrackingTello.py`):

1. **Sense:** `telloGetFrame()` pulls the latest frame from the video stream and resizes it to 360 × 240.
2. **Perceive:** `findFace()` runs the cascade on a grayscale copy (`scaleFactor=1.1`, `minNeighbors=6`), draws every detection, and returns the centre and area of the **largest** one.
3. **Act:** `trackFace()` turns the horizontal offset of that face into a yaw command and sends it to the drone.

## The controller

The setpoint is the vertical centre line of the frame. With frame width $W = 360$:

$$
e_t = c_{x,t} - \frac{W}{2}
$$

$$
u_t = \operatorname{clip}\Big(K_p \cdot e_t + K_d \cdot (e_t - e_{t-1}),\ -100,\ 100\Big)
$$

| Gain | Value | Role |
|---|---|---|
| $K_p$ | 0.4 | Turn toward the face in proportion to how far off-centre it is |
| $K_d$ | 0.4 | Damping: brakes the turn as the error shrinks, to limit overshoot |
| $K_i$ | 0 | Not used. A face held still in frame has no steady disturbance to cancel |

Design notes:

- **The proportional term never saturates on its own.** The worst-case error is $\pm 180$ px, so $K_p \cdot e \le 72$, inside the Tello's $\pm 100$ range. The clip only engages when the derivative term spikes, for example when a face jumps across the frame.
- **The derivative is per frame, not per second.** $e_t - e_{t-1}$ is measured between consecutive frames, so the effective damping scales with the frame rate the laptop achieves.
- **Losing the face is a safe stop.** When no face is detected, all four velocity channels are zeroed and the stored error is reset, so the drone hovers in place instead of continuing to turn.

## Target selection

The cascade can return several faces per frame. The tracker keeps one:

$$
i^{*} = \arg\max_i (w_i \cdot h_i)
$$

The largest box is usually the closest person, which keeps the lock stable when other people walk through the background.

## Run it

**Hardware:** a DJI (Ryze) Tello, and a laptop joined to the Tello's Wi-Fi network.

```bash
pip install djitellopy opencv-python numpy
python FaceTrackingTello.py
```

The drone connects, prints its battery level, starts the video stream and **takes off immediately**. Fly it in an open space.

| Key | Action |
|---|---|
| `s` | Land and exit |

To test the vision pipeline without flying, set `startCounter = 1` in `FaceTrackingTello.py` so the takeoff step is skipped.

## Repository layout

```
FaceTrackingTello.py               main loop: sense → perceive → act
utlis.py                           Tello setup, frame grab, face detection, PD tracking
haarcascade_frontalface_default.xml  OpenCV's pretrained frontal-face cascade
```

## Limitations

- **One axis.** Only yaw is controlled. The drone turns to face you; it does not move toward or away from you, or up and down.
- **Frontal faces only.** The Haar cascade misses profiles, tilted heads and faces in poor light, and it can fire on face-like textures.
- **Latency.** Video crosses Wi-Fi to the laptop and commands go back, so a fast-moving face can leave the frame before the loop reacts.

## Roadmap

- [ ] **Distance hold:** use face area as a range proxy and close a second loop on forward/back velocity.
- [ ] **Altitude hold:** close a third loop on $c_y$ for up/down.
- [ ] **Better detection:** swap the Haar cascade for MediaPipe or a small YOLO face model.
- [ ] **Time-based derivative:** divide by the measured frame interval so damping no longer depends on frame rate.
