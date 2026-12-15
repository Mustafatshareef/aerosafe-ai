# AeroSafe AI — Master Implementation Plan

**Project:** AI-Based Emergency Landing Site Detection for UAVs  
**Status:** Phase 0 — Project Setup Completed  
**Target:** Complete Phases 1–6  
**Simulation Environment:** PX4 SITL + Gazebo  
**Programming Language:** Python  
**AI Framework:** YOLO  
**Flight Control:** MAVSDK-Python  
**License:** MIT

---

# 1. Project Overview

AeroSafe AI is a simulation-based intelligent emergency landing system designed for multirotor UAVs.

The system aims to detect a simulated emergency condition, such as critical battery level, and autonomously identify a suitable emergency landing location using a downward-facing camera and computer vision.

The proposed system consists of five main components:

1. **Emergency Detection:** Detects simulated emergency conditions.
2. **Image Acquisition:** Captures images from the UAV's downward-facing camera.
3. **Hazard Detection:** Uses a YOLO model to identify potential landing hazards.
4. **Safe Landing Planner:** Evaluates candidate landing locations and selects a suitable point.
5. **Autonomous Landing Controller:** Guides the simulated UAV toward the selected landing point and executes landing.

The entire project must initially operate in a controlled simulation environment.

## 1.1 Main Objective

Develop and evaluate a complete simulation pipeline:

**Simulated Failure → Image Capture → Hazard Detection → Landing Site Evaluation → Safe Point Selection → Autonomous Navigation → Landing**

The final objective is to demonstrate a reproducible emergency landing workflow in PX4 SITL and Gazebo.

## 1.2 Important Safety Boundary

This project is a research prototype.

- All autonomous flight tests must remain inside simulation.
- Do not connect the system to a real UAV.
- Do not claim flight safety or real-world readiness.
- Clearly distinguish simulated results from experimentally validated real-world performance.
- If perception, planning, communication, or navigation fails, the system must enter a predefined simulation-safe failure state rather than blindly continuing toward a landing point.

---

# 2. Repository Structure

Maintain the following repository structure. You may add subfolders when technically necessary, but do not remove the main project folders.

```text
AeroSafe-AI/
│
├── sim/
│   ├── worlds/
│   ├── models/
│   ├── config/
│   └── README.md
│
├── perception/
│   ├── camera/
│   ├── detection/
│   ├── models/
│   ├── dataset/
│   ├── inference.py
│   └── README.md
│
├── planning/
│   ├── candidate_generator.py
│   ├── hazard_evaluator.py
│   ├── landing_scorer.py
│   ├── landing_selector.py
│   └── README.md
│
├── control/
│   ├── mavsdk_client.py
│   ├── emergency_manager.py
│   ├── landing_controller.py
│   ├── safety_monitor.py
│   └── README.md
│
├── experiments/
│   ├── scenarios/
│   ├── results/
│   ├── metrics/
│   └── README.md
│
├── scripts/
│   ├── setup_environment.sh
│   ├── launch_simulation.sh
│   ├── run_perception.py
│   ├── run_planner.py
│   └── run_full_pipeline.py
│
├── docs/
│   ├── architecture.md
│   ├── installation.md
│   ├── methodology.md
│   ├── testing.md
│   ├── limitations.md
│   └── figures/
│
├── tests/
│   ├── test_perception.py
│   ├── test_planning.py
│   ├── test_emergency.py
│   └── test_integration.py
│
├── configs/
│   ├── simulation.yaml
│   ├── perception.yaml
│   ├── planner.yaml
│   └── emergency.yaml
│
├── requirements.txt
├── .gitignore
├── LICENSE
└── README.md
```

The structure must reflect the actual implementation. Do not create empty files simply to make the repository appear complete.

---

# 3. Phase 1 — PX4 SITL + Gazebo Setup

**Goal:** Establish a working PX4 SITL and Gazebo simulation environment and perform the first scripted flight.

## Tasks

### 1. Environment setup

- Install and configure WSL2 with Ubuntu.
- Install the required PX4 development dependencies.
- Clone the official PX4-Autopilot repository.
- Install a compatible Gazebo simulation environment.
- Install MAVSDK-Python in an isolated Python environment.
- Document all versions and dependencies.

### 2. Simulation setup

- Launch PX4 SITL.
- Launch Gazebo.
- Load a multirotor model.
- Confirm that the simulated vehicle is connected to the PX4 flight stack.
- Verify telemetry communication.

### 3. Scripted flight

Create a Python script using MAVSDK-Python that:

1. Connects to PX4 SITL.
2. Waits for a valid connection.
3. Checks vehicle health and position-estimate readiness.
4. Arms the simulated UAV.
5. Takes off.
6. Maintains a predefined altitude.
7. Hovers for a configurable duration.
8. Executes a controlled landing.
9. Confirms that the vehicle has landed and disarmed.

### Deliverables

- Working PX4 SITL and Gazebo environment.
- Reproducible launch scripts.
- Successful scripted takeoff, hover, and landing.
- Installation documentation.
- Screenshots or video evidence.

### Completion criteria

Phase 1 is complete only when the entire flight sequence works reliably from a documented launch procedure.

---

# 4. Phase 2 — Downward Camera Integration

**Goal:** Capture and process images from the UAV's downward-facing camera using Python.

## Tasks

### 1. Camera configuration

- Configure a downward-facing camera in Gazebo.
- Verify the camera orientation.
- Set an appropriate image resolution and frame rate.
- Configure the camera topic and image transport.

### 2. Image acquisition

Develop a camera acquisition module that:

- Subscribes to the simulated camera stream.
- Receives images continuously.
- Converts incoming images into OpenCV-compatible frames.
- Handles missing frames and communication interruptions.
- Adds timestamps to received images.
- Saves selected frames for debugging and evaluation.

### 3. Camera visualization

Implement a real-time camera viewer showing:

- Current downward camera image.
- Image resolution.
- Frame rate.
- Image timestamp.
- Camera connection status.

### 4. Camera validation

Test:

- Normal image acquisition.
- Camera disconnection.
- Delayed image delivery.
- Incorrect image format.
- Low-quality or unavailable frames.

### Deliverables

- Working downward camera.
- Python image acquisition module.
- Real-time image viewer.
- Saved sample images.
- Camera integration documentation.

### Completion criteria

Phase 2 is complete when Python can continuously receive, display, timestamp, and save images from the simulated downward-facing camera.

---

# 5. Phase 3 — YOLO Hazard Detection

**Goal:** Detect potential hazards that could make a landing location unsuitable.

## Tasks

### 1. Model selection

Evaluate a suitable lightweight YOLO model.

Consider:

- Detection accuracy.
- Inference speed.
- GPU memory requirements.
- Compatibility with the available environment.
- Ability to detect the selected hazard classes.

Start with an existing pretrained model when suitable. Fine-tuning is optional and must be supported by an appropriate dataset.

### 2. Hazard classes

The initial target classes should include:

- Person
- Bicycle
- Motorcycle
- Car
- Bus
- Truck
- Tree
- Building

Important: Standard pretrained YOLO models may not contain all these classes. Verify the actual model's class names before implementation.

For missing classes:

- Find a suitable publicly available dataset.
- Verify its license and annotation quality.
- Prepare the dataset in the required YOLO format.
- Train or fine-tune a model if necessary.
- Record the training configuration and results.

### 3. Detection pipeline

Implement:

1. Receive an image from Phase 2.
2. Run YOLO inference.
3. Extract bounding boxes.
4. Extract class names.
5. Extract confidence scores.
6. Filter low-confidence detections using configurable thresholds.
7. Return structured detection results.
8. Draw bounding boxes and labels for visualization.

### 4. Output format

Use a consistent structured format:

```json
{
  "timestamp": 0.0,
  "image_width": 1280,
  "image_height": 720,
  "detections": [
    {
      "class_name": "person",
      "confidence": 0.91,
      "bbox": [420, 180, 510, 390]
    }
  ]
}
```

The timestamp and coordinates must be generated from the actual input image and detections.

### 5. Testing

Evaluate detection performance using:

- Precision.
- Recall.
- mAP where ground-truth annotations are available.
- Inference latency.
- Frames per second.
- Per-class detection performance.

### Deliverables

- Working YOLO inference pipeline.
- Verified model and class mapping.
- Hazard detection visualization.
- Dataset documentation if fine-tuning is performed.
- Evaluation results.

### Completion criteria

Phase 3 is complete when the system can detect the selected hazard classes in Gazebo camera images and produce structured detection outputs.

---

# 6. Phase 4 — Safe Landing Point Selection

**Goal:** Identify and rank candidate landing locations based on detected hazards.

This phase is the main planning component of AeroSafe AI.

## Tasks

### 1. Candidate landing locations

Generate candidate landing points inside the downward camera field of view.

Each candidate must have:

- Image coordinates.
- Estimated ground position, when calibration and altitude information permit.
- Evaluated hazard proximity.
- A landing suitability score.
- A validity status.

### 2. Hazard evaluation

For each candidate:

- Calculate its distance from detected hazards in image space.
- Apply configurable safety margins.
- Penalize candidates close to people, vehicles, trees, and buildings.
- Reject candidates that overlap detected hazards.
- Reject candidates outside the valid image region.
- Reject candidates whose geometry or ground mapping is unreliable.

**Important:** Pixel distance is not physical distance. Do not treat image-space separation as metres.

If physical distances are required, implement and document:

- Camera intrinsic calibration.
- Camera orientation and extrinsic calibration.
- UAV altitude estimation.
- Ground-plane projection or another justified mapping method.

Account for perspective and projection uncertainty.

### 3. Landing area evaluation

A safe landing point is not necessarily a single safe pixel.

Evaluate a landing region around each candidate. The region should account for:

- UAV landing footprint.
- Position uncertainty.
- Hazard safety margins.
- Image boundaries.
- Ground visibility and confidence.

The planner should reject a candidate if the required landing region is not sufficiently observable.

### 4. Scoring system

Implement a configurable scoring model.

Example:

```text
Landing Score =
    Hazard Clearance Score
  + Ground Visibility Score
  + Candidate Validity Score
  - Uncertainty Penalty
  - Boundary Penalty
```

The exact weights must be configurable and documented.

Do not claim that the planner finds the globally safest location unless the search space and optimization method justify that claim.

### 5. Candidate selection

The planner must:

1. Generate candidate locations.
2. Evaluate each landing region.
3. Reject invalid candidates.
4. Calculate scores.
5. Rank valid candidates.
6. Select the highest-ranked candidate.
7. Return a clear failure result if no candidate meets the minimum requirements.

### 6. Visualization

Create a visualization showing:

- Detected hazards.
- Rejected landing candidates.
- Valid landing candidates.
- Selected landing region.
- Safety margins.
- Candidate scores.

### Deliverables

- Candidate generator.
- Hazard evaluator.
- Landing scoring algorithm.
- Landing point selector.
- Visualization.
- Unit tests and documented test cases.

### Completion criteria

Phase 4 is complete when the planner can select a valid landing region in controlled test images, reject unsafe candidates, and report when no suitable location exists.

---

# 7. Phase 5 — Complete Emergency Landing Pipeline

**Goal:** Integrate perception, planning, and flight control into one simulation-based autonomous workflow.

## Main workflow

```text
NORMAL FLIGHT
     |
     v
SIMULATED FAILURE
     |
     v
EMERGENCY MANAGER
     |
     v
CAPTURE DOWNWARD IMAGE
     |
     v
YOLO HAZARD DETECTION
     |
     v
LANDING SITE PLANNER
     |
     v
VALID LANDING LOCATION?
     |
  YES|             NO
     |              |
     v              v
SELECT SITE     FAILURE HANDLING
     |              |
     v              v
NAVIGATE TO      SAFE HOLD /
SELECTED SITE    PREDEFINED SIMULATION
     |           FAILURE STATE
     v
VERIFY TARGET AND LANDING CONDITIONS
     |
     v
CONTROLLED DESCENT
     |
     v
LANDING CONFIRMATION
     |
     v
MISSION COMPLETE
```

## Tasks

### 1. Emergency detection

Create an emergency manager that can trigger a simulated emergency through:

- Critical battery simulation.
- Manually injected emergency event.
- Other documented simulated failure conditions.

The emergency trigger must be configurable and reproducible.

Do not assume that a battery percentage alone represents the actual energy required to reach a landing point. For the prototype, use a clearly defined simulated trigger and document its limitations.

### 2. System integration

Connect:

- PX4 SITL.
- Gazebo camera.
- Image acquisition.
- YOLO inference.
- Landing planner.
- MAVSDK-Python controller.

Use clearly defined interfaces between components.

### 3. Landing-site selection

After emergency detection:

- Capture a fresh camera frame.
- Validate image freshness and quality.
- Run hazard detection.
- Generate landing candidates.
- Evaluate candidate landing regions.
- Select a valid location only if it passes all configured constraints.

### 4. Navigation

Implement simulated navigation toward the selected landing location.

Requirements:

- Convert the selected target into an appropriate navigation target.
- Validate coordinate transformations.
- Monitor vehicle position.
- Monitor navigation progress.
- Handle target loss or invalid target coordinates.
- Prevent descent before reaching and verifying the target region.

### 5. Autonomous landing

The controller must:

- Confirm that the selected target remains valid.
- Monitor vehicle state and position.
- Execute a controlled descent.
- Monitor landing status.
- Confirm touchdown and disarm.
- Record the complete sequence.

### 6. Failure handling

Implement explicit failure handling for:

- Camera unavailable.
- Stale image.
- YOLO inference failure.
- No hazards detected when the image is invalid.
- No valid landing candidate.
- Planner timeout.
- MAVSDK connection loss.
- PX4 navigation failure.
- Target location unavailable.
- Landing confirmation timeout.

A missing detection must never automatically be interpreted as a safe landing area.

If the system cannot establish a valid landing site, it must not invent a target. It must enter a predefined simulation-safe state and record the reason.

### 7. State machine

Implement an explicit state machine:

```text
IDLE
  |
  v
NORMAL_FLIGHT
  |
  v
EMERGENCY_DETECTED
  |
  v
IMAGE_ACQUISITION
  |
  v
HAZARD_DETECTION
  |
  v
LANDING_SITE_PLANNING
  |
  v
TARGET_VALIDATION
  |
  v
NAVIGATION_TO_TARGET
  |
  v
LANDING
  |
  v
LANDED
```

Failure states must be defined separately:

```text
PERCEPTION_FAILURE
PLANNING_FAILURE
NAVIGATION_FAILURE
COMMUNICATION_FAILURE
LANDING_FAILURE
```

Each state must have:

- Entry conditions.
- Exit conditions.
- Timeout behavior.
- Logging.
- Failure handling.

### Deliverables

- Integrated emergency landing pipeline.
- Emergency manager.
- State machine.
- MAVSDK navigation controller.
- Landing verification.
- End-to-end simulation demonstration.
- Failure-handling tests.

### Completion criteria

Phase 5 is complete only when a simulated emergency can trigger the full pipeline and the UAV can autonomously select a valid simulated landing location, navigate to it, and land successfully.

---

# 8. Phase 6 — Evaluation, Results, Video, and Write-up

**Goal:** Evaluate the system scientifically and produce a reproducible technical report.

## 8.1 Experimental scenarios

Create repeatable Gazebo scenarios.

Minimum scenarios:

1. Empty landing area.
2. Landing area containing a person.
3. Landing area containing a vehicle.
4. Landing area containing trees.
5. Landing area containing buildings.
6. Multiple hazards in one image.
7. Multiple possible landing regions.
8. No valid landing region.
9. Camera failure.
10. YOLO inference failure.
11. Planner failure.
12. Communication interruption.
13. Emergency triggered during normal flight.
14. Selected landing target becomes invalid.

Add scenarios when necessary to evaluate specific limitations.

## 8.2 Performance metrics

Measure and report:

### Perception

- Precision.
- Recall.
- mAP.
- Inference latency.
- FPS.
- Per-class performance.

### Planning

- Number of generated candidates.
- Number of rejected candidates.
- Number of valid candidates.
- Selected landing score.
- Hazard clearance.
- Planning execution time.
- No-valid-site detection rate.

### Control and landing

- Emergency detection delay.
- Time from emergency to target selection.
- Navigation time.
- Landing success rate.
- Landing position error.
- Total emergency-to-landing time.
- Failure handling success rate.

### System performance

- CPU usage.
- GPU usage.
- RAM usage.
- GPU memory usage.
- Average processing latency.
- End-to-end pipeline latency.

Only report measurements obtained from actual experiments.

## 8.3 Comparative experiments

Where practical, compare:

- Random candidate selection.
- Nearest-valid-candidate selection.
- Proposed hazard-aware scoring method.

Use identical scenarios and evaluation conditions.

Do not manufacture results or claim improvements without measured evidence.

## 8.4 Reproducibility

For each experiment, record:

- Scenario identifier.
- Software versions.
- Model version.
- Configuration.
- Random seed when applicable.
- Start and end timestamps.
- System performance.
- Experiment outcome.
- Failure reason, if any.

Store results in CSV or JSONL format.

## 8.5 Video demonstration

Produce a clear demonstration video showing:

1. Gazebo environment.
2. UAV normal flight.
3. Simulated emergency trigger.
4. Downward camera image.
5. YOLO detections.
6. Landing candidate generation.
7. Landing score visualization.
8. Selected landing location.
9. Autonomous navigation.
10. Controlled descent.
11. Landing confirmation.

Use synchronized timestamps where possible.

## 8.6 Technical write-up

Prepare a research-style report containing:

1. Abstract.
2. Introduction.
3. Problem Statement.
4. Research Objectives.
5. Related Work.
6. System Architecture.
7. Simulation Environment.
8. Camera Integration.
9. YOLO Hazard Detection.
10. Landing Site Planning Algorithm.
11. Emergency Control Architecture.
12. Experimental Methodology.
13. Results.
14. Discussion.
15. Limitations.
16. Future Work.
17. Conclusion.
18. References.

All figures, tables, and numerical results must come from actual implementation or properly cited sources.

### Deliverables

- Experiment scenarios.
- Raw experiment logs.
- Evaluation scripts.
- Metrics tables and graphs.
- Demonstration video.
- Technical report.
- Updated README.

### Completion criteria

Phase 6 is complete when the results can be reproduced, the limitations are documented, and the final report and demonstration accurately reflect the implemented system.

---

# 9. Engineering Requirements

These requirements apply to all phases.

## 9.1 Code quality

- Use modular Python code.
- Use type hints where practical.
- Add meaningful docstrings.
- Avoid unnecessary global variables.
- Centralize configurable parameters.
- Handle exceptions explicitly.
- Use structured logging.
- Avoid hardcoded machine-specific paths.
- Keep simulation and algorithm logic separated.

## 9.2 Configuration

Put adjustable parameters in YAML configuration files.

Examples:

- Camera resolution.
- Camera topic.
- YOLO model path.
- Confidence threshold.
- Landing footprint.
- Hazard safety margins.
- Candidate grid density.
- Minimum landing score.
- Emergency trigger threshold.
- Navigation timeout.
- Landing timeout.

## 9.3 Testing

Each module must have independent tests.

Use:

- Unit tests.
- Integration tests.
- Simulation tests.
- Failure-injection tests.

Do not mark a phase complete merely because the Python scripts execute without errors.

## 9.4 Documentation

Update documentation whenever an implementation changes.

Every phase must have:

- Implementation description.
- Installation or configuration instructions.
- Test instructions.
- Results.
- Known limitations.

---

# 10. Implementation Rules for the AI Coding Agent

You are responsible for implementing the entire AeroSafe AI project, not merely describing how it could be implemented.

Follow these rules strictly:

1. Inspect the existing repository before changing anything.
2. Preserve existing working code and configurations.
3. Identify what is already implemented and what is missing.
4. Do not assume any phase is complete without evidence.
5. Implement the phases sequentially from Phase 1 to Phase 6.
6. Do not skip a phase because a later phase appears easier.
7. Create actual working code, not pseudocode or placeholder functions.
8. Install dependencies only when necessary and document them.
9. Verify compatibility between PX4, Gazebo, ROS 2 if used, MAVSDK, Python, and the camera integration.
10. Do not mix incompatible Gazebo and PX4 versions.
11. Test each component before integrating it.
12. Run the full simulation pipeline after integration.
13. Fix implementation errors before proceeding.
14. Do not fabricate test results, screenshots, logs, metrics, or successful runs.
15. If a required component cannot be implemented because of missing hardware, dependencies, or environment restrictions, explain the exact blocker and provide a reproducible alternative where possible.
16. Do not replace an actual implementation with a mock and present it as a real simulation result.
17. Keep the project runnable through documented scripts.
18. Update README.md and relevant documentation after each completed phase.
19. Maintain a progress report with completed tasks, pending tasks, test evidence, and known issues.
20. Never claim that the system is ready for real-world UAV deployment.

## 10.1 Phase Completion Report

After completing each phase, create or update:

`docs/PROGRESS_REPORT.md`

Use this format:

```text
Phase:
Status: NOT STARTED / IN PROGRESS / BLOCKED / COMPLETED

Implemented:
- ...

Files created or modified:
- ...

Tests executed:
- ...

Test results:
- ...

Evidence:
- ...

Known issues:
- ...

Remaining tasks:
- ...

Next phase:
- ...
```

A phase can only be marked COMPLETED when its completion criteria are met and supported by test evidence.

---

# 11. Final Project Acceptance Criteria

The project is considered complete only when all of the following are demonstrated:

- [ ] PX4 SITL and Gazebo launch reliably.
- [ ] Scripted takeoff, hover, and landing work.
- [ ] Python receives downward camera images.
- [ ] Camera images can be displayed and saved.
- [ ] YOLO detects the selected hazard classes.
- [ ] Hazard detection results are structured and timestamped.
- [ ] Candidate landing locations are generated.
- [ ] Landing regions are evaluated against hazards.
- [ ] Invalid landing regions are rejected.
- [ ] A valid landing region is selected when one exists.
- [ ] The planner reports failure when no valid site exists.
- [ ] Emergency conditions can be injected reproducibly.
- [ ] All components are integrated.
- [ ] The UAV navigates to the selected simulated landing location.
- [ ] The UAV executes a controlled landing.
- [ ] Landing confirmation is recorded.
- [ ] Failure scenarios are tested.
- [ ] Performance metrics are calculated from actual runs.
- [ ] Experiment logs are saved.
- [ ] Demonstration video is produced.
- [ ] Technical report is completed.
- [ ] All known limitations are documented.

---

# 12. Final Instruction

Start by inspecting the current repository and generating a factual implementation audit.

Then implement the project sequentially:

**Phase 1 → Phase 2 → Phase 3 → Phase 4 → Phase 5 → Phase 6**

Do not stop after creating a plan.

Do not merely generate example code.

Work on the actual project files, run the required commands, test the implementation, fix errors, and document the results.

If a phase is blocked, report the blocker precisely and continue only with tasks that do not depend on the blocked component.

The final objective is a complete, reproducible, simulation-based AeroSafe AI research prototype with a working emergency landing pipeline, documented experiments, measured results, and a technical report.

**Scientific integrity is mandatory: implemented features, simulated demonstrations, measured results, assumptions, and future work must always be clearly distinguished.**