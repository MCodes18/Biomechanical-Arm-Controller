# Stable Biomechanical Reaching Control in MuJoCo

This project implements a biologically inspired reaching controller for a planar biomechanical arm using the MuJoCo physics engine. The goal is to model and study goal-directed reaching behavior using muscle-like actuators, task-space feedback, and stability-aware control—drawing inspiration from computational neuroscience and motor control research.

---

## Motivation

Human reaching movements are smooth, goal-directed, and stable despite nonlinear musculoskeletal dynamics and delayed feedback. This project explores how such behavior can emerge from:

- Error-driven task-space control
- Muscle antagonism and co-contraction
- Feedback stabilization near a target

Rather than prescribing joint trajectories, the controller computes actions based on fingertip position error, mirroring biological sensorimotor control principles.

---

## Model Overview

- **Simulator**: MuJoCo
- **Degrees of Freedom**:
  - Shoulder (hinge, planar)
  - Elbow (hinge, planar)
- **Actuation**:
  - Shoulder flexor & extensor (muscle actuators)
  - Elbow flexor & extensor (muscle actuators)
- **End-effector**: Fingertip site
- **Target**: Fixed mocap body in task space

The arm is modeled as a two-link planar system with realistic mass, damping, and muscle activation dynamics.

---

## Control Approach

The controller operates in two phases:

### 1. Reaching Phase (Task-Space Control)

- Fingertip position error is computed in Cartesian space
- A Jacobian-based mapping converts task-space velocity commands into joint-space velocities
- Damped least-squares inversion is used for numerical stability
- Joint velocities are translated into antagonist muscle activations

### 2. Capture & Hold Phase (Stabilization)

- When the fingertip enters a defined capture radius around the target:
  - Active control is disabled
  - Low-level muscle co-contraction maintains posture
- This prevents oscillation and “spring-back” behavior common in high-gain controllers

This design reflects biological strategies such as impedance control and postural stabilization after target acquisition.

---

## Visualizations

The project produces:

- **Distance-to-target vs time** plots
- **Fingertip trajectory in task space (X–Z plane)**
- Visual confirmation of capture radius and stabilization

These plots are generated automatically at the end of each run.

---

## Key Observations

- High task-space gains can cause oscillatory or repulsive behavior near the target
- Capture timing (`MIN_REACH_TIME`) strongly affects stability
- Pure co-contraction is sufficient to maintain target contact without explicit tracking
- Controller behavior closely resembles biological reaching phenomena such as overshoot and corrective motion
- A detailed research reflection is available in `notes/research_notes.md`.

---

## How to Run

### Requirements

- Python 3.9+
- MuJoCo
- NumPy
- Matplotlib

Install dependencies:

```bash
pip install mujoco numpy matplotlib
```

## Run the simulation:

(Ensure virtual environment is created and activated)
python reaching_controller.py

## Project Relevance:

This project aligns with research in:

Computational neuroscience

Motor control and sensorimotor integration

Biomechanics and musculoskeletal modeling

Robotics and operational-space control

It serves as a computational study of how biological constraints influence movement planning and stabilization.

## Future Extensions:

Moving or dynamic targets

Signal-dependent noise in muscle activations

Learning-based gain adaptation

Extension to 3D arm models
