Control and Stabilization of a Simulated Musculoskeletal Arm for Target Reaching

1. Motivation and Objective:
   My objective of the project is to explore the intersection of robotics, biomechanics and motor control provided having no formal background in robotics or neuroscience at the start. For learning and demonstration purposes, I built a concrete, working system through research.
   Some of the specific aims were:
   • To design and simulate a biomechanical, muscle-actuated arm in MuJoCo
   • To implement a task-space reaching controller that moves the arm’s fingertip to a spatial target
   • To achieve stable target acquisition without oscillations or spring-back behaviour
   Initially I wanted to explore OpenSim, a prominent software system for biomechanical modelling but due to compatibility issues, I went ahead with MuJoCo (Multi-Joint dynamics with Contact) – a general-purpose physics engine to simulate the model. Instead of focusing on optimal performance, the emphasis of the project was more on interpretability, biological plausibility and learning.
2. System Design
   Biomechanical Model:
   The simulated system consists of the following,
   • A fixed base
   • Two rigid links – upper arm and forearm
   • Two hinge joints – shoulder and elbow
   • Four muscle actuators arranged as agonist-antagonist pairs (flexor and extensor for each joint)
   Here, the muscles apply force through a tendon attached to a joint, allowing joint torques to transpire from differential muscle activation. To reflect realistic physical constraints, joint damping and gravity were included. A small, green colour spherical site at the hand represents the fingertip. It serves as the task-space point of interest. A spherical target body defines the goal position.
3. Control Approach:
   3.1- Task-Space Jacobian Control:
   This work is relevant to understanding how the human nervous system controls movement. The brain doesn't compute joint angles. It thinks about where the hand should go. My controller mimics this by using task-space control and muscle coordination, similar to biological motor control where the controller operates in Cartesian space:
4. Cartesian error is computed by comparing the fingertip position with the target position.
5. Desired fingertip velocity is generated using proportional-derivative (PD) feedback based on the motion.
6. Joint velocities are mapped to fingertip velocities by the Jacobian matrix.
7. A damped least-squares inverse of the Jacobian is used to compute joint velocity commands.
   The arm initially goes back due to the control to assess the location of target in the Cartesian space and then moves forward. This approach enables the controller to reason in terms of where the hand should move more than how each joint should rotate, aligning more closely with biological motor control theories.
   3.2- Muscle-Based Actuation:
   Joint velocity commands were translated into muscle activations using antagonistic control:
   • Positive joint motion increase activation of the agonist muscle and decrease activation of the antagonist muscle.
   • Negative motion reverses the control.
   A baseline activation level was maintained at all times, modeling muscle tone and co-contraction rather than idealized torque control.
8. Stability and Capture Strategy:
   4.1- Observed Problem: Oscillation and Spring-Back
   Key challenges included in the simulation were, the arm
   • overshot the target
   • oscillated around
   • repeatedly moved away after touching the target briefly (spring-back).
   They were encountered while continuously attempting to correct minute errors in a muscle-driven system with delay and inertia. The parameters were adjusted finely to enable proper simulation of arm for demonstration purposes.
   4.2- Capture and Hold Mechanism:
   This mechanism consists of two parts. In the first part, we are observing whether the fingertip has reached within the radius of the target and has touched it after a minimum elapsed time to ensure the simulation does not end soon and is clearly viewed by the user. On capturing, we transition into the hold phase, where disabling Jacobian-based control results into passive stabilizing of arm through co-contraction, preventing spring-backs and maintaining the overall posture. Co-contraction is defined as the simultaneous activation of agonist and antagonist muscles around a joint, making the model more biologically plausible.
9. Visualization and Analysis:
   To analyze the movement of the arm throughout the simulation, two visualizations were implemented:

1) Distance-to-target vs. time: It demonstrates convergence, capture and stabilization and confirms the termination of active control.
2) Fingertip trajectory in task space (X-Z plane): Shows the path taken by the hand and indicates target acquisition. Also includes the target location and capture radius.
   5.1 Github Link:
   The repository consists of the code, results and visualization relevant to the project.

6. Key Learnings:
   Through this project, I was able to grasp a basic understanding of:
   • Jacobian-based task-space control
   • Damped least-squares inverse kinematics
   • Muscle-based actuation and co-contraction
   • Stability issues in feedback-controlled biomechanical systems
   • Significance of state-dependent control switching
   Overall, it gave me insights on how biologically based control requires knowing when to stop controlling apart from just how to control.
7. Challenges Encountered:
   Some of the challenges faced were-
   • Understanding the Jacobian without prior robotics background
   • Debugging instability caused by continuous feedback
   • Differentiating between modeling errors and control design issues
   • Balancing responsiveness and stability in muscle activations
   Continuous experimentation and careful observation were needed to overcome these challenges instead of just purely theoretical solutions.
8. Relevance to Future Research:
   This project aligns with my interest to possibly research in:
   • Computational Neuroscience
   • Computational Biology
   • Motor control and biomechanics
   • Human-inspired robotics
   I want to integrate my interests in the field of biological sciences with my computer science major and explore more on the interdisciplinary field through projects and research topics like human inspired modelling and simulation and more.
9. Conclusion:
   This project represents an independent exploration into biomechanical control systems. Despite beginning with no formal background in robotics or neuroscience, through this project I learned how to implement, debug and analyze a stable muscle-driven reaching controller. It emphasizes learning through building and overall engagement towards interdisciplinary research in motor control and computational modeling.
