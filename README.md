# Autonomous Robot Navigation in Partially Unknown Environments

### A Comparative Study of Repeated A*, D* Lite, and Adaptive A* Algorithms

![Python](https://img.shields.io/badge/Python-3.14-blue)
![Tests](https://img.shields.io/badge/Tests-164%20Passed-brightgreen)
![Algorithms](https://img.shields.io/badge/Algorithms-3-purple)
![Experiments](https://img.shields.io/badge/Experimental%20Runs-2160-orange)
![Domain](https://img.shields.io/badge/Domain-AI%20%26%20Robotics-teal)
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![GitHub Repository](https://img.shields.io/badge/GitHub-Repository-181717?logo=github)](https://github.com/srinivaspothireddy/autonomous-robot-navigation)


**Author:** Srinivas Chakravarthy Pothireddy  
**University:** Northeastern University, Boston, MA, USA  
**College:** Khoury College of Computer Sciences  
**Program:** Master of Science in Artificial Intelligence  
**Course:** CS5100 — Foundations of Artificial Intelligence  
**Instructor:** Professor Chris Amato  
**Semester:** Fall 2026

---

## Project Overview

This research project investigates autonomous robot navigation
in partially unknown environments through a comparative
evaluation of three heuristic search algorithms:

- Repeated A*
- D* Lite
- Adaptive A*

The project explores how different search and replanning
strategies influence computational efficiency, navigation
performance, scalability, and adaptability as a robot
incrementally discovers previously unknown obstacles.

A Python-based simulation and benchmarking framework is
developed to evaluate these algorithms under controlled
synthetic environments and standardized external benchmark
datasets from the Moving AI Lab.

The study establishes a foundation for further research in
autonomous systems, intelligent agents, robotic path planning,
and Physical AI.

---

## Table of Contents

### Research Overview

- [Project Overview](#project-overview)
- [Abstract](#abstract)
- [Research Motivation](#research-motivation)
- [Algorithm Overview](#algorithm-overview)

### System Design and Implementation

- [System Architecture](#system-architecture)
- [Repository Structure](#repository-structure)
- [Installation and Dependencies](#installation-and-dependencies)
- [Execution Instructions](#execution-instructions)

### Experimental Research

- [Experimental Methodology](#experimental-methodology)
- [Evaluation Metrics and Formulas](#evaluation-metrics-and-formulas)
- [Experimental Results](#experimental-results)
- [Visualizations and Animations](#visualizations-and-animations)
- [Correctness Testing](#correctness-testing)
- [Reproducibility](#reproducibility)

### Research Discussion

- [Research Limitations](#research-limitations)
- [Future Research Directions](#future-research-directions)
- [References](#references)

### Academic Information and Publication

- [Author](#author)
- [Acknowledgments](#acknowledgments)
- [Research Artifacts](#research-artifacts)
- [Citation](#citation)
- [Research Contribution and Academic Disclaimer](#research-contribution-and-academic-disclaimer)
- [License](#license)
- [Contact and Collaboration](#contact-and-collaboration)
- [Project Status](#project-status)
- [Final Research Statement](#final-research-statement)

---

## Abstract

Autonomous robot navigation in partially unknown environments
requires efficient path planning and replanning as previously
unknown obstacles are discovered during movement. Traditional
heuristic search approaches, such as Repeated A*, perform
fresh searches whenever an existing path becomes invalid,
potentially introducing redundant computational overhead.

This study presents a comparative evaluation of three
heuristic search algorithms: Repeated A*, D* Lite, and
Adaptive A*. While Repeated A* serves as the baseline,
D* Lite incrementally repairs previous search solutions,
and Adaptive A* improves heuristic estimates using
information acquired from previous searches.

A unified simulation and benchmarking framework was developed
to evaluate computational efficiency, navigation performance,
scalability, and the impact of sensing radius. The experimental
evaluation consists of 240 benchmark configurations, comprising
2,160 experimental executions across synthetic grid environments
and standardized 512 × 512 grid maps from the Moving AI Lab.

Experimental results demonstrate that D* Lite achieves a
96.08% aggregate reduction in state expansions and a 6.28×
aggregate planning speedup compared with Repeated A* on
external benchmark datasets. Adaptive A* demonstrates limited
performance improvements under the evaluated configurations.

Increasing the sensing radius from one to three cells reduces
mean path overhead by approximately 49%, highlighting the
importance of environmental perception in autonomous navigation.
All three algorithms successfully reach their goals across
all reachable benchmark configurations.

The findings demonstrate the computational advantages of
incremental search in large-scale, partially unknown
environments and establish a foundation for future research
in dynamic environments, learning-based path planning,
and physical robotic systems.

**Keywords:** Artificial Intelligence, Autonomous Navigation,
Robotics, Heuristic Search, Repeated A*, D* Lite, Adaptive A*,
Incremental Search, Path Planning, Replanning, Physical AI.

---

## Research Motivation

Autonomous robots operating in real-world environments often
have incomplete knowledge of their surroundings. Previously
unknown obstacles may be discovered during navigation,
requiring robots to dynamically update their understanding
of the environment and revise their planned paths.

Such challenges are particularly relevant to:

- Autonomous mobile robots (AMRs)
- Autonomous vehicles
- Warehouse and industrial robotics
- Search and rescue robots
- Planetary exploration rovers
- Intelligent autonomous agents

Traditional heuristic search algorithms, such as A*, provide
optimal path planning under appropriate assumptions about
the known environment. However, repeatedly performing fresh
searches whenever environmental information changes can
introduce significant computational overhead, particularly
in large-scale environments.

Incremental search and adaptive heuristic search algorithms
offer alternative approaches by reusing information acquired
during previous searches.

This research is motivated by understanding the effectiveness
of these different search strategies and identifying the
conditions under which they provide computational and
navigation advantages.

### Research Question

> Can reusing previous search information improve autonomous
> navigation efficiency compared with repeated heuristic search
> in partially unknown environments?

### Research Objectives

1. **Develop a unified autonomous navigation framework**

   Design and implement a simulation environment supporting
   grid-based navigation, local sensing, obstacle discovery,
   path planning, and dynamic replanning.

2. **Implement and compare three heuristic search algorithms**

   - Repeated A* — baseline repeated heuristic search.
   - D* Lite — incremental search and path repair.
   - Adaptive A* — adaptive heuristic learning and reuse.

3. **Evaluate computational efficiency**

   Compare state expansions, priority queue insertions,
   planning time, and overall simulation time.

4. **Investigate algorithm scalability**

   Evaluate algorithm performance across different grid
   dimensions, obstacle densities, and benchmark difficulty
   levels.

5. **Analyze the impact of sensing radius**

   Investigate how increased environmental perception
   influences replanning frequency, navigation path cost,
   path overhead, and computational performance.

6. **Evaluate navigation quality and reliability**

   Compare actual navigation path costs against an offline
   optimal reference obtained using Breadth-First Search
   (BFS) with complete environmental knowledge.

7. **Validate performance using external benchmark datasets**

   Extend the evaluation beyond synthetic environments
   using standardized grid maps and navigation scenarios
   from the Moving AI Lab.

8. **Establish a foundation for future research**

   Explore opportunities for extending classical search
   algorithms toward dynamic environments, reinforcement
   learning, learning-based heuristics, and physical
   robotic systems.

### Research Scope

This project focuses on the comparative implementation and
empirical evaluation of existing heuristic search algorithms
rather than proposing a new path-planning algorithm.

The primary contribution is a unified, reproducible
experimental framework that evaluates the computational
efficiency, scalability, navigation quality, and sensing
behavior of three distinct search strategies under
consistent experimental conditions.

---

## Algorithm Overview

The framework implements three heuristic search algorithms
from scratch in Python. Each algorithm operates under the
same environmental assumptions, movement constraints,
sensing mechanism, and replanning conditions.

### 1. Repeated A*

Repeated A* serves as the baseline algorithm in this study.

A* evaluates states using the following evaluation function:

$$
f(s) = g(s) + h(s)
$$

Where:

- $g(s)$ represents the accumulated path cost from the
  current start state to state $s$.
- $h(s)$ represents the estimated remaining cost from
  state $s$ to the goal.
- $f(s)$ represents the estimated total path cost through
  state $s$.

The implementation uses the Manhattan distance heuristic:

$$
h(s) = |r_s-r_g| + |c_s-c_g|
$$

Where $(r_s,c_s)$ and $(r_g,c_g)$ represent the coordinates
of the current state and goal, respectively.

#### Operational Workflow

1. Observe the surrounding environment using local sensing.
2. Update the robot's known environment.
3. Compute a path using A* if no valid path exists.
4. Move along the planned path.
5. Detect previously unknown obstacles during navigation.
6. If the remaining path becomes invalid, perform a fresh
   A* search from the robot's current position.
7. Repeat until the goal is reached or no feasible path exists.

#### Characteristics

- Performs forward search from the current position to the goal.
- Uses a priority queue ordered by the evaluation function.
- Does not retain search states between planning calls.
- Uses a fixed Manhattan distance heuristic.
- Computes an optimal path within the current planning map.
- May introduce redundant computation during repeated searches.

**Reference:** Hart, Nilsson, and Raphael (1968).

**Implementation:** [algorithms/astar.py](algorithms/astar.py)

---

### 2. D* Lite

D* Lite is an incremental heuristic search algorithm designed
to efficiently repair previous search solutions when edge
costs change.

Unlike Repeated A*, D* Lite retains search information across
planning calls and performs a backward search from the goal
toward the robot's current position.

For each state, D* Lite maintains two cost estimates:

- $g(s)$: The maintained cost-to-go estimate.
- $rhs(s)$: The one-step lookahead cost-to-go estimate.

The one-step lookahead value is defined as:

$$
rhs(s) =
\begin{cases}
0, & s = s_{goal} \\
\min_{s' \in Succ(s)} [c(s,s') + g(s')], & \text{otherwise}
\end{cases}
$$

Where:

- $Succ(s)$ represents the successor states of $s$.
- $c(s,s')$ represents the transition cost between states.

A state is locally consistent when:

$$
g(s) = rhs(s)
$$

A state is locally inconsistent when:

$$
g(s) \neq rhs(s)
$$

D* Lite prioritizes inconsistent states using a
two-component priority key.

$$
m(s) = \min(g(s),rhs(s))
$$

$$
k_1(s) = m(s) + h(s_{start},s) + k_m
$$

$$
k_2(s) = m(s)
$$

$$
Key(s) = [k_1(s),k_2(s)]
$$

The priority keys are compared lexicographically.
The key modifier $k_m$ accounts for movement of the
robot's current start position.

#### Operational Workflow

1. Initialize all state cost estimates to infinity.
2. Set the goal state's $rhs$ value to zero.
3. Insert the goal state into the priority queue.
4. Perform backward search to establish a valid path.
5. Extract a path from the robot's current position
   toward the goal.
6. Move along the path while sensing the environment.
7. Accumulate newly discovered obstacle information.
8. When the remaining path becomes invalid:
   - Update the robot's current start position.
   - Update the key modifier.
   - Update affected states and their cost estimates.
   - Repair the search solution using ComputeShortestPath.
   - Extract an updated path.
9. Repeat until the goal is reached or no feasible path exists.

#### Characteristics

- Performs backward search from the goal toward the start.
- Retains state cost estimates and priority queue information.
- Repairs previous search solutions incrementally.
- Reduces redundant state expansions in many environments.
- Computes an optimal path within the current planning map.
- Introduces additional bookkeeping and priority queue overhead.

**Reference:** Koenig and Likhachev (2002).

**Implementation:** [algorithms/dstar_lite.py](algorithms/dstar_lite.py)

---

### 3. Adaptive A*

Adaptive A* improves subsequent A* searches by updating
heuristic estimates using information obtained from
previous successful searches.

Unlike D* Lite, Adaptive A* performs a fresh forward search
during each planning call. However, it retains learned
heuristic values across searches.

The evaluation function remains:

$$
f(s) = g(s) + h(s)
$$

After a successful search, the heuristic values of expanded
states are updated using:

$$
h_{new}(s) = g(s_{goal}) - g(s)
$$

Where:

- $g(s_{goal})$ represents the optimal path cost obtained
  during the completed search.
- $g(s)$ represents the accumulated cost from the start
  state to an expanded state.
- $h_{new}(s)$ represents the updated heuristic estimate.

The updated heuristic values are retained in a persistent
heuristic cache and reused during subsequent planning calls.

#### Operational Workflow

1. Initialize the heuristic cache.
2. Perform an A* search using Manhattan distance or
   previously learned heuristic values.
3. Upon successful completion, update the heuristic
   values of expanded states.
4. Store the updated values in the heuristic cache.
5. Move along the planned path while sensing the environment.
6. If the remaining path becomes invalid, perform a fresh
   A* search using the retained heuristic information.
7. Update the heuristic cache after each successful search.
8. Repeat until the goal is reached or no feasible path exists.

#### Characteristics

- Performs forward search from the current position to the goal.
- Retains learned heuristic values across planning calls.
- Reinitializes search-specific data structures for each search.
- Uses experience from previous searches to improve estimates.
- Preserves heuristic admissibility and consistency under
  the evaluated assumptions of a fixed goal, an initially
  consistent heuristic, and nondecreasing edge costs.
- Performance improvements depend on the usefulness of
  previously learned heuristic information.

**Reference:** Koenig and Likhachev (2005).

**Implementation:** [algorithms/adaptive_astar.py](algorithms/adaptive_astar.py)

---

### Algorithm Comparison

| Characteristic | Repeated A* | D* Lite | Adaptive A* |
|---|---|---|---|
| Search direction | Forward | Backward | Forward |
| Search strategy | Fresh search | Incremental repair | Fresh search with adaptive heuristics |
| Reuses previous search information | No | Yes | Yes |
| Retained information | None | State costs and priority queue | Learned heuristic values |
| Heuristic | Manhattan distance | Manhattan distance | Manhattan distance and learned values |
| Replanning mechanism | Restart search | Repair previous solution | Restart with updated heuristics |
| Persistent planner state | No | Yes | Yes |
| Additional bookkeeping | Low | Higher | Heuristic cache |
| Optimality on current planning map | Yes | Yes | Yes |
| Research role | Baseline | Incremental search | Adaptive heuristic search |

### Optimality Considerations

All three algorithms compute optimal paths with respect
to the robot's current planning map under the assumptions
used in this study.

However, because the robot initially possesses incomplete
environmental knowledge, the complete navigation trajectory
is not guaranteed to be globally optimal relative to the
fully known environment.

An offline Breadth-First Search (BFS) reference using
complete environmental knowledge is therefore used to
evaluate actual navigation path quality.

---

## System Architecture

The project follows a modular software architecture that
separates environment representation, robot perception,
path planning, autonomous navigation, experimental execution,
performance analysis, and visualization.

This modular design enables independent algorithm development,
consistent experimental evaluation, and future integration
of additional planning and learning-based approaches.

### High-Level Architecture

```mermaid
flowchart TD
    A["Command-Line Interface - main.py"]

    A --> B["Benchmark Framework"]
    A --> C["Visualization and Animation"]
    A --> D["Results Analysis"]
    A --> E["Correctness Testing"]

    B --> F["Environment and Dataset Management"]

    F --> G["Synthetic Grid Generator"]
    F --> H["Moving AI Dataset Loader"]

    G --> I["Ground Truth Environment"]
    H --> I

    B --> J["Navigation Simulator"]
    I --> J

    J --> K["Robot and Local Sensing"]
    K --> L["Robot Planning Map"]

    L --> M["Path Planning Algorithms"]

    M --> N["Repeated A*"]
    M --> O["D* Lite"]
    M --> P["Adaptive A*"]

    N --> Q["Planned Path"]
    O --> Q
    P --> Q

    Q --> J

    J --> R["Performance Metrics"]
    R --> S["Experimental Results - CSV"]

    S --> D
    S --> C

    D --> T["Comparative Analysis"]
    C --> U["Research Plots and GIFs"]
```

### Architectural Components

| Component | Responsibility |
|---|---|
| Command-Line Interface | Central entry point for experiments, analysis, visualization, animation, and testing |
| Environment | Represents the ground truth grid, obstacles, movement constraints, and transition costs |
| Robot | Maintains the current position, environmental knowledge, planning map, and navigation history |
| Local Sensing | Discovers previously unknown cells and obstacles within a configurable sensing radius |
| Navigation Simulator | Coordinates sensing, planning, replanning, movement, and termination |
| Planning Algorithms | Implements Repeated A*, D* Lite, and Adaptive A* |
| Dataset Generator | Generates reproducible synthetic grid environments |
| Dataset Loader | Loads external Moving AI maps and navigation scenarios |
| Benchmark Framework | Executes controlled comparative experiments |
| Metrics | Collects computational and navigation performance measurements |
| Analysis | Processes experimental results and computes comparative statistics |
| Visualization | Generates environment plots, navigation comparisons, and research charts |
| Animation | Generates animated GIFs illustrating autonomous navigation |
| Correctness Testing | Validates individual components and algorithm behavior |

### Environment Representation

The simulation maintains three distinct representations
of the environment.

#### 1. Ground Truth Environment

Represents the actual environment, including all free cells
and obstacles.

- Contains complete environmental information.
- Used by the sensing mechanism and movement validation.
- Used by the offline BFS reference for optimal path evaluation.
- Not directly exposed to the path planning algorithms.

#### 2. Robot Knowledge Map

Represents the robot's progressively acquired knowledge
of the environment.

Each cell is classified as:

| Cell Type | Representation |
|---|---:|
| Unknown | -1 |
| Free | 0 |
| Blocked | 1 |

The knowledge map is updated as the robot senses its
surrounding environment during navigation.

#### 3. Robot Planning Map

Represents the environment used by the path planning
algorithms.

The current implementation follows an optimistic
exploration strategy:

- Known free cells are traversable.
- Unknown cells are initially considered traversable.
- Discovered obstacles are marked as blocked.

This separation ensures that planning decisions are based
on the robot's available environmental knowledge rather
than complete ground truth information.

### Autonomous Navigation Workflow

```mermaid
flowchart TD
    A(["Start Navigation"]) --> B["Initialize Environment and Robot"]

    B --> C{"Goal reached?"}

    C -->|Yes| N(["Navigation Successful"])
    C -->|No| D["Sense Local Environment"]

    D --> E["Update Knowledge and Planning Maps"]

    E --> F{"Valid remaining path exists?"}

    F -->|Yes| J["Select Next Movement"]
    F -->|No| G["Execute Planning or Replanning"]

    G --> H{"Feasible path found?"}

    H -->|No| O(["Navigation Unsuccessful"])
    H -->|Yes| I["Store Planned Path"]

    I --> J

    J --> K["Validate and Execute Movement"]

    K --> L["Update Position and Navigation History"]

    L --> M{"Safety or execution limit reached?"}

    M -->|Yes| O
    M -->|No| C
```

### Navigation Cycle

During each navigation cycle, the simulator performs
the following operations:

1. **Sense**

   Observe cells within the configured sensing radius
   around the robot's current position.

2. **Update**

   Incorporate newly observed environmental information
   into the robot's knowledge and planning maps.

3. **Plan or Replan**

   Execute the selected planning algorithm when no valid
   path exists or when a newly discovered obstacle
   invalidates the remaining planned path.

4. **Move**

   Execute the next valid movement along the planned path.

5. **Record**

   Update navigation history and collect computational
   and navigation performance measurements.

6. **Repeat**

   Continue until the goal is reached, no feasible path
   exists, or an execution safety limit is encountered.

### Benchmark Execution Workflow

```mermaid
flowchart TD
    A["Generate or Load Environment"]
    A --> B["Select Start and Goal"]
    B --> C["Compute Offline BFS Reference"]
    C --> D["Initialize Independent Algorithm Runs"]

    D --> E["Repeated A*"]
    D --> F["D* Lite"]
    D --> G["Adaptive A*"]

    E --> H["Collect Performance Metrics"]
    F --> H
    G --> H

    H --> I["Validate Navigation Results"]
    I --> J["Aggregate Repeated Executions"]
    J --> K["Save Results to CSV"]
    K --> L["Comparative Analysis"]
    L --> M["Generate Research Visualizations"]
```

Each algorithm is evaluated using the same underlying
environment, start and goal positions, sensing radius,
movement constraints, and replanning conditions.

Independent robot and planner instances are initialized
for each execution to prevent information leakage between
algorithms or experimental repetitions.

### Technology Stack

| Technology | Application |
|---|---|
| Python | Core implementation |
| NumPy | Grid representation and numerical operations |
| Pandas | Experimental data processing and analysis |
| Matplotlib | Research visualization |
| Pillow | GIF animation generation |
| Pytest | Automated correctness testing |
| Heapq | Priority queue implementation |
| Moving AI Lab | External benchmark datasets |
| Mermaid | Architecture and workflow documentation |

The modular architecture allows future integration of
additional search algorithms, dynamic obstacle models,
alternative sensing strategies, learning-based planners,
and physical robotics simulation frameworks.

---

## Repository Structure

The repository is organized into modular components,
separating algorithm implementations, simulation logic,
dataset management, experimental execution, visualization,
and correctness testing.

```text
autonomous_robot_navigation/
│
├── algorithms/
│   ├── __init__.py
│   ├── astar.py
│   ├── dstar_lite.py
│   └── adaptive_astar.py
│
├── simulation/
│   ├── __init__.py
│   ├── environment.py
│   ├── robot.py
│   └── simulator.py
│
├── datasets/
│   ├── __init__.py
│   ├── generator.py
│   ├── loader.py
│   ├── DATASET_LICENSE.md
│   ├── SHA256SUMS.txt
│   ├── maps/
│   │   └── random/
│   │       ├── random-map/
│   │       └── random-scen/
│   └── scenarios/
│
├── experiments/
│   ├── __init__.py
│   ├── benchmark.py
│   ├── metrics.py
│   └── analysis.py
│
├── visualization/
│   ├── __init__.py
│   ├── grid_plot.py
│   ├── results_plot.py
│   └── animation.py
│
├── tests/
│   ├── reference_bfs.py
│   ├── test_correctness.py
│   └── test_adaptive_astar.py
│
├── results/
│   ├── metrics/
│   └── plots/
│
├── demo_visualization.py
├── demo_navigation_comparison.py
├── demo_scalability_plots.py
├── demo_sensing_plots.py
├── demo_external_plots.py
├── demo_animation.py
│
├── main.py
├── requirements.txt
├── .gitignore
├── LICENSE
├── NOTICE
└── README.md
```


### Core Modules

#### algorithms/

Contains independent implementations of the three
heuristic search algorithms.

| File | Description |
|---|---|
| `astar.py` | A* heuristic search implementation used by the Repeated A* navigation strategy |
| `dstar_lite.py` | Incremental heuristic search with persistent state costs and priority queue information |
| `adaptive_astar.py` | Adaptive heuristic search with persistent learned heuristic values |

#### simulation/

Contains the core autonomous navigation simulation framework.

| File | Description |
|---|---|
| `environment.py` | Grid representation, obstacle management, neighboring states, and movement costs |
| `robot.py` | Robot position, local sensing, environmental knowledge, planning map, and movement history |
| `simulator.py` | Autonomous navigation, path planning, replanning, movement execution, and metrics collection |

#### datasets/

Provides synthetic environment generation and external
benchmark dataset integration.

| File or Directory | Description |
|---|---|
| `generator.py` | Reproducible synthetic grid generation using configurable dimensions, obstacle densities, and random seeds |
| `loader.py` | Loading and processing external Moving AI grid maps and navigation scenarios |
| `maps/random/random-map/` | Moving AI Random512 benchmark maps |
| `maps/random/random-scen/` | Corresponding benchmark navigation scenarios |
| `scenarios/` | Directory reserved for additional scenario data organization |
| `DATASET_LICENSE.md` | External benchmark dataset licensing and attribution |
| `SHA256SUMS.txt` | SHA-256 integrity checksums for the 18 selected external benchmark files |


#### experiments/

Contains the experimental benchmarking and analysis framework.

| File | Description |
|---|---|
| `benchmark.py` | Scalability, sensing radius, and external benchmark execution |
| `metrics.py` | Performance metric calculations, result validation, and aggregation |
| `analysis.py` | Comparative analysis, reliability evaluation, expansion reduction, planning speedup, and path quality analysis |

#### visualization/

Provides reusable visualization and animation components.

| File | Description |
|---|---|
| `grid_plot.py` | Environment, robot knowledge, and navigation path visualization |
| `results_plot.py` | Experimental performance charts and comparative research visualizations |
| `animation.py` | Animated GIF generation illustrating autonomous robot navigation |

#### tests/

Contains automated correctness tests covering:

- Environment representation and obstacle management
- Robot sensing and movement
- A* search correctness
- D* Lite incremental replanning
- Adaptive A* heuristic learning
- Autonomous navigation
- Reachable and unreachable environments
- Randomized correctness validation
- BFS-based optimality verification

The complete test suite contains 164 automated test cases.

### Demonstration Scripts

| Script | Description |
|---|---|
| `demo_visualization.py` | Ground truth environment and robot knowledge visualization |
| `demo_navigation_comparison.py` | Comparative navigation paths and final environmental knowledge |
| `demo_scalability_plots.py` | Scalability experiment visualizations |
| `demo_sensing_plots.py` | Sensing radius experiment visualizations |
| `demo_external_plots.py` | External benchmark performance visualizations |
| `demo_animation.py` | Animated navigation demonstrations for all three algorithms |

### Research Outputs

The `results/` directory contains generated experimental
data and research visualizations.

#### results/metrics/

Contains CSV files representing:

- Aggregated experimental results
- Scalability analysis
- Sensing radius analysis
- External benchmark analysis
- Navigation reliability
- Algorithm performance comparisons
- Expansion reduction and planning speedup
- Path quality and navigation overhead

Smoke-test outputs use separate filename prefixes to
prevent overwriting the full experimental results.

#### results/plots/

Contains the generated research visualizations:

| Visualization Category | Number of Outputs |
|---|---:|
| Environment and navigation comparison | 3 |
| Scalability analysis | 5 |
| Sensing radius analysis | 7 |
| External benchmark analysis | 9 |
| Navigation GIF animations | 3 |
| **Total** | **27** |

The complete visualization collection consists of
24 static research plots and 3 animated navigation
demonstrations.

### Project Entry Point

The `main.py` file provides a centralized command-line
interface for executing experiments, demonstrations,
analysis, visualization, animation, and correctness tests.

This design allows researchers to reproduce individual
components of the study without manually invoking
multiple internal Python modules.

### Dependency Management

The `requirements.txt` file specifies the version-pinned
third-party Python dependencies required to execute
the project.

### Repository Administration and Licensing

| File | Description |
|---|---|
| `.gitignore` | Version control exclusions for virtual environments, caches, temporary files, smoke-test outputs, and unused benchmark datasets |
| `LICENSE` | Apache License 2.0 governing the original software implementation |
| `NOTICE` | Copyright, academic attribution, and third-party acknowledgment information |
| `README.md` | Comprehensive technical documentation, experimental methodology, research findings, and reproducibility instructions |

External benchmark datasets remain subject to their
original licensing and attribution requirements,
as documented in [DATASET_LICENSE.md](datasets/DATASET_LICENSE.md).

---

## Installation and Dependencies

### Prerequisites

- Python 3.14 (development environment)
- Python package manager (pip)
- Git
- Terminal or command-line interface

The project is implemented entirely in Python and does not
require a GPU, specialized robotics hardware, or external
machine learning frameworks.

### 1. Clone the Repository

```bash
git clone https://github.com/srinivaspothireddy/autonomous-robot-navigation.git
cd autonomous-robot-navigation
```

### 2. Create a Virtual Environment

Creating an isolated Python virtual environment is
recommended to prevent dependency conflicts with other
Python projects.

```bash
python3.14 -m venv .venv
```

### 3. Activate the Virtual Environment

#### macOS and Linux

```bash
source .venv/bin/activate
```

#### Windows (PowerShell)

```powershell
.\.venv\Scripts\Activate.ps1
```

### 4. Upgrade pip

```bash
python -m pip install --upgrade pip
```

### 5. Install Project Dependencies

```bash
python -m pip install -r requirements.txt
```

All required third-party Python packages and their
versions are specified in `requirements.txt`.

### Project Dependencies

| Package | Version | Purpose |
|---|---|---|
| NumPy | 2.5.5 | Grid representation and numerical operations |
| Pandas | 3.1.2 | Experimental data processing, aggregation, and CSV analysis |
| Matplotlib | 3.11.2 | Research plots and navigation visualizations |
| Pillow | 13.0.0 | Animated GIF generation |
| Pytest | 9.2.0 | Automated correctness and regression testing |

The versions listed above correspond to the packages
installed in the project development environment.

Additional indirect dependencies are automatically
resolved and installed by pip.

### Python Standard Library

The project also utilizes built-in Python modules,
including:

| Module | Purpose |
|---|---|
| heapq | Priority queue implementation |
| collections | Deque and default dictionary data structures |
| itertools | Priority queue counters |
| time | Computational performance measurement |
| pathlib | File and directory management |
| argparse | Command-line argument parsing |
| subprocess | Execution of scripts and test suites |
| sys | Python interpreter integration |
| os | Environment configuration |

These modules are included with Python and do not require
separate installation.

### 6. Verify Dependency Installation

```bash
python -m pip check
```

Expected output:

```text
No broken requirements found.
```

### 7. Verify Project Installation

Execute the automated correctness test suite:

```bash
python main.py --experiment test
```

Expected result:

```text
164 passed
```

The execution time may vary depending on the operating
system, Python environment, and hardware configuration.

### 8. Run a Quick Demonstration

To verify the environment and visualization components:

```bash
python main.py --experiment demo
```

To execute all three navigation algorithms:

```bash
python main.py --experiment navigation
```

To generate navigation animations:

```bash
python main.py --experiment animation
```

### 9. Deactivate the Virtual Environment

After completing the experiments:

```bash
deactivate
```

### Dependency Management and Reproducibility

The project uses version-pinned dependencies to improve
experimental reproducibility.

The requirements file contains project-specific
dependencies rather than all packages installed in the
original development environment.

All three path planning algorithms are implemented from
scratch without relying on external pathfinding libraries,
robotics frameworks, or machine learning libraries.

The experimental framework is CPU-based and can be
executed without specialized GPU hardware.

Computational performance measurements may vary across
hardware configurations, operating systems, Python
versions, and system workloads.

---

## Execution Instructions

The project provides a centralized command-line interface
through `main.py`, allowing users to execute demonstrations,
benchmark experiments, statistical analysis, research
visualizations, animations, and automated correctness tests.

All commands should be executed from the project root
directory with the Python virtual environment activated.

### Command-Line Interface

```bash
python main.py --help
```

### Available Operations

| Operation | Description |
|---|---|
| `demo` | Visualize the environment and robot knowledge |
| `navigation` | Compare all three navigation algorithms |
| `scalability` | Execute synthetic scalability benchmarks |
| `sensing` | Evaluate the impact of sensing radius |
| `external-random` | Execute Moving AI external benchmarks |
| `analysis` | Regenerate analysis from existing results |
| `visualize` | Generate all static research visualizations |
| `animation` | Generate navigation GIF animations |
| `test` | Execute automated correctness tests |

---

### 1. Environment Demonstration

```bash
python main.py --experiment demo
```

Visualizes the ground truth environment and the robot's
initial environmental knowledge.

Output:

- `results/plots/01_environment_and_robot_knowledge.png`

This demonstration illustrates the distinction between
complete environmental information and the robot's
locally acquired knowledge.

---

### 2. Autonomous Navigation Comparison

```bash
python main.py --experiment navigation
```

Executes Repeated A*, D* Lite, and Adaptive A* within
the same demonstration environment.

The demonstration compares:

- Navigation trajectories
- Goal-reaching success
- Path cost
- Planning calls and replanning frequency
- State expansions
- Priority queue insertions
- Computational performance
- Final environmental knowledge

Outputs:

- `results/plots/02_navigation_comparison.png`
- `results/plots/03_final_knowledge_comparison.png`

---

### 3. Scalability Benchmark

#### Full Experiment

```bash
python main.py --experiment scalability
```

Evaluates algorithm scalability across different grid
dimensions and obstacle densities.

| Parameter | Configuration |
|---|---|
| Grid dimensions | 10×10, 25×25, 50×50, 100×100 |
| Obstacle densities | 10%, 20%, 30% |
| Random seeds | 42, 43, 44, 45, 46 |
| Sensing radius | 1 |
| Algorithms | 3 |
| Repetitions | 3 |
| Benchmark configurations | 60 |
| Experimental executions | 540 |
| Aggregated result records | 180 |

#### Smoke Test

```bash
python main.py --experiment scalability --smoke-test
```

Executes a reduced benchmark consisting of two grid
dimensions, one obstacle density, one random seed,
and one repetition.

- Benchmark configurations: 2
- Experimental executions: 6

Primary output:

- `results/metrics/scalability_results.csv`

Additional summary, reliability, and comparative analysis
CSV files are generated automatically.

---

### 4. Sensing Radius Benchmark

#### Full Experiment

```bash
python main.py --experiment sensing
```

Evaluates how increased environmental perception
influences computational performance, replanning
frequency, navigation cost, and path quality.

| Parameter | Configuration |
|---|---|
| Grid dimensions | 25×25, 50×50, 100×100 |
| Obstacle densities | 10%, 20%, 30% |
| Random seeds | 42, 43, 44, 45, 46 |
| Sensing radii | 1, 2, 3 |
| Algorithms | 3 |
| Repetitions | 3 |
| Benchmark configurations | 135 |
| Experimental executions | 1,215 |
| Aggregated result records | 405 |

#### Smoke Test

```bash
python main.py --experiment sensing --smoke-test
```

Executes a reduced benchmark using a 25×25 grid,
10% obstacle density, random seed 42, and all
three sensing radii.

- Benchmark configurations: 3
- Experimental executions: 9

Primary output:

- `results/metrics/sensing_results.csv`

Additional summary, reliability, paired comparison,
and algorithm comparison CSV files are generated.

---

### 5. Moving AI External Benchmark

#### Full Experiment

```bash
python main.py --experiment external-random
```

Evaluates algorithm performance using standardized
512×512 random grid maps from the Moving AI Lab.

| Parameter | Configuration |
|---|---|
| Grid dimensions | 512×512 |
| Obstacle densities | 10%, 20%, 30% |
| Map identifiers per density | 0, 1, 2 |
| Total maps | 9 |
| Scenario buckets | 10, 25, 50, 75, 100 |
| Sensing radius | 1 |
| Algorithms | 3 |
| Repetitions | 3 |
| Benchmark configurations | 45 |
| Experimental executions | 405 |
| Aggregated result records | 135 |

#### Smoke Test

```bash
python main.py --experiment external-random --smoke-test
```

Executes a reduced external benchmark using:

- Map: random512-10-0
- Scenario buckets: 10 and 25
- Sensing radius: 1
- Algorithms: 3
- Repetitions: 3
- Benchmark configurations: 2
- Experimental executions: 18

Primary output:

- `results/metrics/external_random_results.csv`

Additional CSV files include overall performance,
obstacle density analysis, scenario difficulty analysis,
navigation reliability, and comparative statistics.

The required Moving AI map and scenario files must be
available in the expected dataset directory before
executing this benchmark.

---

### 6. Experimental Results Analysis

```bash
python main.py --experiment analysis
```

Regenerates statistical analysis and comparative summaries
using previously generated benchmark results without
rerunning the full benchmark experiments.

Input files:

- `results/metrics/scalability_results.csv`
- `results/metrics/sensing_results.csv`
- `results/metrics/external_random_results.csv`

The analysis includes:

- State expansion reduction
- Planning speedup
- Navigation reliability
- Path cost and path overhead
- Scalability comparisons
- Sensing radius comparisons
- Obstacle density comparisons
- Scenario difficulty comparisons

This operation preserves the original benchmark result
files while regenerating derived analysis CSV files.

---

### 7. Research Visualizations

```bash
python main.py --experiment visualize
```

Generates all 24 static research visualizations,
including:

- Environment and robot knowledge plots
- Navigation path comparisons
- Scalability performance charts
- Sensing radius performance charts
- External benchmark comparisons
- State expansion reduction charts
- Planning speedup charts
- Navigation path quality comparisons

Visualization scripts are executed in headless mode
using the Matplotlib Agg backend.

Output directory:

- `results/plots/`

The benchmark visualization scripts use existing
experimental CSV files rather than rerunning the
full benchmark experiments.

---

### 8. Navigation Animations

```bash
python main.py --experiment animation
```

Generates animated GIFs demonstrating autonomous
navigation using each of the three algorithms.

Outputs:

- `results/plots/25_repeated_astar_navigation.gif`
- `results/plots/26_dstar_lite_navigation.gif`
- `results/plots/27_adaptive_astar_navigation.gif`

The animations illustrate:

- Robot movement
- Local sensing
- Obstacle discovery
- Environmental knowledge updates
- Planned navigation paths
- Replanning behavior
- Cumulative state expansions
- Goal-reaching status

Animations are generated in headless mode without
requiring interactive visualization windows.

---

### 9. Automated Correctness Testing

```bash
python main.py --experiment test
```

Executes the complete automated correctness test suite
using Pytest.

Alternatively:

```bash
python -m pytest tests/ -v
```

The complete test suite contains 164 test cases.

Expected result:

```text
164 passed
```

---

### Smoke-Test Mode

The `--smoke-test` option provides smaller benchmark
configurations for rapid functional validation.

It is supported by:

- `scalability`
- `sensing`
- `external-random`

| Experiment | Configurations | Executions |
|---|---:|---:|
| Scalability | 2 | 6 |
| Sensing radius | 3 | 9 |
| External benchmark | 2 | 18 |
| **Total** | **7** | **33** |

Smoke-test result files use the `smoke_` filename
prefix, preventing them from overwriting the full
research benchmark results.

The smoke tests are intended for functional validation
rather than drawing statistically meaningful research
conclusions.

### Full Experimental Execution

To reproduce the complete experimental evaluation,
execute the following commands sequentially:

```bash
python main.py --experiment test

python main.py --experiment scalability

python main.py --experiment sensing

python main.py --experiment external-random

python main.py --experiment analysis

python main.py --experiment visualize

python main.py --experiment animation
```

| Experiment | Configurations | Executions | Aggregated Records |
|---|---:|---:|---:|
| Scalability | 60 | 540 | 180 |
| Sensing radius | 135 | 1,215 | 405 |
| External benchmark | 45 | 405 | 135 |
| **Total** | **240** | **2,160** | **720** |

Full benchmark execution may require considerable
computational time depending on hardware performance
and system workload.

Existing full benchmark result files and generated
visualizations may be overwritten when the corresponding
experiments or visualization commands are executed.

To reproduce the analysis and visualizations without
rerunning the full benchmark experiments, execute:

```bash
python main.py --experiment analysis
python main.py --experiment visualize
python main.py --experiment animation
```

This requires the original benchmark result CSV files
to be available in the results directory.

---

## Experimental Methodology

The experimental methodology is designed to provide a
controlled, consistent, and reproducible comparison of
Repeated A*, D* Lite, and Adaptive A* in partially
unknown environments.

The evaluation consists of three complementary experimental
studies:

1. Scalability across synthetic grid environments.
2. Impact of sensing radius on autonomous navigation.
3. Performance evaluation using external benchmark datasets.

### 1. Environmental Assumptions

The simulation operates under the following assumptions:

| Parameter | Assumption |
|---|---|
| Environment | Two-dimensional occupancy grid |
| Environmental knowledge | Initially partially unknown |
| Obstacle behavior | Static |
| Robot movement | Four-connected movement |
| Movement directions | North, South, East, West |
| Transition cost | Uniform unit cost |
| Diagonal movement | Not permitted |
| Sensing model | Local Manhattan-distance sensing |
| Sensor accuracy | Perfect within sensing range |
| Unknown cells | Initially considered traversable |
| Goal position | Fixed and known |
| Replanning trigger | Missing or invalid remaining path |
| Computational platform | CPU-based simulation |

Although obstacles remain static in the ground truth
environment, the robot's planning map changes dynamically
as previously unknown obstacles are discovered.

Consequently, the path planning algorithms must adapt to
changes in their available environmental knowledge.

### 2. Movement Model

The robot operates within a four-connected grid.

For a state represented by coordinates $(r,c)$, the
possible neighboring states are:

$$
N(r,c) =
\{(r-1,c),(r+1,c),(r,c-1),(r,c+1)\}
$$

A movement is permitted only when the destination is
within the environment boundaries and both states are
traversable.

The transition cost is defined as:

$$
c(s,s') =
\begin{cases}
1, & \text{valid adjacent movement} \\
\infty, & \text{otherwise}
\end{cases}
$$

For a navigation trajectory $P$ containing $n+1$ states:

$$
P = (s_0,s_1,\ldots,s_n)
$$

The total navigation path cost is:

$$
C(P) = \sum_{i=0}^{n-1} c(s_i,s_{i+1})
$$

Under the uniform unit-cost movement model, the navigation
path cost is equivalent to the number of executed movements.

### 3. Local Sensing Model

The robot observes environmental cells within a configurable
Manhattan-distance sensing radius.

A cell $s'$ is observable from the robot's current
position $s$ when:

$$
|r_s-r_{s'}| + |c_s-c_{s'}| \leq R
$$

Where $R$ represents the sensing radius.

For an interior cell in an unrestricted grid, the total
number of observable cells, including the robot's current
position, is:

$$
N(R) = 1 + 2R(R+1)
$$

| Sensing Radius | Maximum Observable Cells | Relative Coverage |
|---:|---:|---:|
| 1 | 5 | 1.0× |
| 2 | 13 | 2.6× |
| 3 | 25 | 5.0× |

The actual number of observable cells may be smaller
near environment boundaries.

The sensing model does not incorporate sensor noise,
occlusion, measurement uncertainty, or physical
sensor limitations.

### 4. Synthetic Environment Generation

Synthetic environments are generated using configurable
grid dimensions, obstacle densities, and deterministic
random seeds.

The same generated environments are used across all
three algorithms to ensure consistent comparisons.

The synthetic benchmarks evaluate two complementary
research dimensions.

#### Experiment A: Scalability

Investigates how algorithm performance changes as
environment size and obstacle density increase.

| Parameter | Values |
|---|---|
| Grid dimensions | 10×10, 25×25, 50×50, 100×100 |
| Obstacle densities | 10%, 20%, 30% |
| Random seeds | 42, 43, 44, 45, 46 |
| Sensing radius | 1 |
| Algorithms | 3 |
| Repetitions per algorithm | 3 |

Number of benchmark configurations:

$$
4 \times 3 \times 5 = 60
$$

Number of experimental executions:

$$
60 \times 3 \times 3 = 540
$$

Number of aggregated result records:

$$
60 \times 3 = 180
$$

#### Experiment B: Sensing Radius

Investigates how increased environmental perception
affects navigation quality, replanning frequency,
and computational performance.

| Parameter | Values |
|---|---|
| Grid dimensions | 25×25, 50×50, 100×100 |
| Obstacle densities | 10%, 20%, 30% |
| Random seeds | 42, 43, 44, 45, 46 |
| Sensing radii | 1, 2, 3 |
| Algorithms | 3 |
| Repetitions per algorithm | 3 |

Number of unique underlying environments:

$$
3 \times 3 \times 5 = 45
$$

Number of benchmark configurations:

$$
45 \times 3 = 135
$$

Number of experimental executions:

$$
135 \times 3 \times 3 = 1215
$$

Number of aggregated result records:

$$
135 \times 3 = 405
$$

The same underlying environments are evaluated at all
three sensing radii, enabling paired comparisons of
the effects of increased environmental perception.

### 5. External Benchmark Dataset

To evaluate performance beyond internally generated
environments, the project utilizes standardized grid-based
pathfinding benchmarks from the Moving AI Lab.

Dataset source:

[Moving AI Lab - Grid-Based Pathfinding Benchmarks](https://www.movingai.com/benchmarks/grids.html)

#### Experiment C: External Random Grid Benchmark

The Random512 dataset is selected because it provides
large-scale environments with controlled obstacle densities,
making it suitable for extending the synthetic scalability
experiments.

| Parameter | Values |
|---|---|
| Dataset category | Random grid maps |
| Grid dimensions | 512×512 |
| Cells per environment | 262,144 |
| Obstacle densities | 10%, 20%, 30% |
| Map identifiers | 0, 1, 2 per density |
| Total maps | 9 |
| Scenario buckets | 10, 25, 50, 75, 100 |
| Sensing radius | 1 |
| Algorithms | 3 |
| Repetitions per algorithm | 3 |

The following map identifiers are evaluated:

```text
random512-10-0
random512-10-1
random512-10-2

random512-20-0
random512-20-1
random512-20-2

random512-30-0
random512-30-1
random512-30-2
```

One scenario is selected from each of the five specified
scenario buckets for every map.

The scenario buckets provide a range of reference path
lengths and serve as a proxy for navigation problem
difficulty.

However, a higher scenario bucket does not necessarily
guarantee greater computational difficulty for every
algorithm.

Number of benchmark configurations:

$$
3 \times 3 \times 5 = 45
$$

Number of experimental executions:

$$
45 \times 3 \times 3 = 405
$$

Number of aggregated result records:

$$
45 \times 3 = 135
$$

#### Dataset Adaptation

The original Moving AI benchmark scenarios use an
octile-distance movement model that permits diagonal
movement.

This project evaluates all algorithms using a
four-connected, unit-cost movement model.

Therefore:

- The original benchmark maps are retained.
- The benchmark start and goal coordinates are retained.
- Dataset coordinates are converted into the simulation's
  row-column representation.
- Diagonal movement is disabled.
- Original octile reference costs are not used as the
  optimal path-cost baseline.

Instead, a separate BFS reference is computed using the
project's four-connected movement constraints.

### 6. Offline Optimal Path Reference

Breadth-First Search (BFS) is used as an offline reference
to determine the shortest feasible path under complete
environmental knowledge.

Because all valid movements have uniform unit cost,
BFS provides an optimal path-cost reference for the
evaluated movement model.

For each benchmark environment, BFS is executed using
the ground truth map to determine:

- Whether the goal is reachable.
- The optimal path cost between the start and goal.
- The reference cost for navigation quality evaluation.

Let:

$$
L^* = C(P_{BFS})
$$

Where $L^*$ represents the optimal path cost under
complete environmental knowledge.

For an autonomous navigation trajectory with cost $L$:

$$
L \geq L^*
$$

The additional navigation cost is:

$$
\Delta L = L-L^*
$$

The percentage path overhead is:

$$
O = \frac{L-L^*}{L^*} \times 100
$$

For successful navigation where the start and goal
coincide, path overhead is defined as zero.

Path overhead is evaluated only for successful
navigation trajectories with a valid optimal reference.

BFS is used exclusively for offline validation and
navigation quality evaluation. Its complete environmental
knowledge is not provided to the three navigation
algorithms.

### 7. Experimental Fairness

To maintain consistent experimental conditions, all
three algorithms are evaluated using identical:

- Ground truth environments.
- Start and goal positions.
- Initial environmental knowledge.
- Sensing radii.
- Movement constraints.
- Transition costs.
- Replanning conditions.
- Execution safety limits.

Independent robot, environment, and planner instances
are initialized for each experimental execution.

Search information is retained only within an individual
navigation execution according to the corresponding
algorithm's design.

No learned heuristics, state costs, or previous search
solutions are transferred between independent
experimental executions.

### 8. Repeated Execution and Runtime Aggregation

Each full benchmark configuration is executed three
times per algorithm.

The algorithm execution order is rotated across
repetitions to reduce systematic execution-order bias.

Deterministic navigation and computational metrics are
checked for consistency across repeated executions.

Runtime measurements are aggregated using the median
to reduce the influence of occasional timing fluctuations.

The framework also records minimum and maximum
planning times across repetitions.

The repetitions are intended to improve runtime
measurement reliability rather than represent
independent randomly generated environments.

### 9. Correctness and Reliability Validation

Each experimental execution is validated against
the simulation's movement constraints and offline
BFS reference.

Validation includes:

- Correct initial robot position.
- Valid navigation movements.
- Absence of obstacle collisions.
- Correct goal position for successful navigation.
- Consistency between trajectory length and path cost.
- Navigation path cost not below the BFS optimal cost.
- Successful navigation for BFS-reachable configurations.

Unreachable environments are retained for reliability
evaluation rather than silently discarded.

Performance comparisons requiring successful navigation
are conducted using matched successful configurations.

The framework distinguishes between overall success
across all evaluated environments and success across
BFS-reachable environments.

### 10. Comparative Evaluation Strategy

The study uses two distinct reference mechanisms.

#### Computational Performance Baseline

Repeated A* is used as the baseline for evaluating:

- State expansion reduction.
- Priority queue insertion reduction.
- Planning speedup.
- Simulation runtime improvement.
- Replanning behavior.

D* Lite and Adaptive A* are compared independently
against Repeated A* under matched experimental
conditions.

#### Navigation Quality Reference

Offline BFS is used as the reference for evaluating:

- Goal reachability.
- Optimal path cost.
- Navigation path overhead.
- Additional movements caused by incomplete knowledge.

This separation ensures that computational efficiency
and navigation quality are evaluated independently.

### 11. Experimental Summary

| Experiment | Configurations | Algorithms | Repetitions | Executions | Aggregated Records |
|---|---:|---:|---:|---:|---:|
| Scalability | 60 | 3 | 3 | 540 | 180 |
| Sensing radius | 135 | 3 | 3 | 1,215 | 405 |
| External benchmark | 45 | 3 | 3 | 405 | 135 |
| **Total** | **240** | | | **2,160** | **720** |

In addition to the benchmark experiments, the framework
includes 164 automated correctness tests.

The experimental design provides a structured empirical
evaluation of search information reuse, computational
scalability, environmental perception, and autonomous
navigation quality.

---

## Evaluation Metrics and Formulas

The experimental framework evaluates each algorithm across
four primary dimensions:

- Computational efficiency
- Navigation performance
- Reliability and correctness
- Comparative algorithm performance

### 1. Computational Efficiency Metrics

#### State Expansions

The total number of state expansions performed across
all planning and replanning operations during an
autonomous navigation execution.

$$
E_{total} = \sum_{i=1}^{K} E_i
$$

Where:

- $K$ is the total number of planning calls.
- $E_i$ is the number of state expansions during
  planning call $i$.

For Repeated A* and Adaptive A*, expansions represent
states expanded during forward heuristic search.

For D* Lite, expansions represent state-processing
operations that update the maintained cost estimates
during incremental search.

Repeated processing of the same state is counted
separately.

#### Generated Nodes

The cumulative number of priority queue insertions
performed across all planning operations.

$$
G_{total} = \sum_{i=1}^{K} G_i
$$

This metric measures priority queue activity rather
than the number of unique states discovered.

#### Total Planning Time

The cumulative computational time spent performing
initial planning and subsequent replanning operations.

$$
T_{planning} = \sum_{i=1}^{K} t_i
$$

Where $t_i$ represents the execution time of
planning call $i$.

Planning time includes the algorithm-specific operations
required to produce or repair a navigation path.

For D* Lite, this includes initialization, relevant
state updates, incremental search, and path extraction.

Planning time excludes the simulator's independent
sensing and movement operations.

#### Average Planning Time per Call

$$
T_{avg} = \frac{T_{planning}}{K}
$$

This metric measures the average computational cost
of an individual planning operation.

It is defined when at least one planning call occurs.

#### Total Simulation Time

The complete execution time of the autonomous navigation
simulation, including:

- Local sensing
- Environmental knowledge updates
- Planning and replanning
- Robot movement
- Navigation history updates
- Simulation control operations

$$
T_{simulation} = t_{end} - t_{start}
$$

Unlike planning time, simulation time captures the
overall computational cost of the navigation process.

Runtime measurements are reported in milliseconds
for comparative analysis.

### 2. Navigation Performance Metrics

#### Navigation Path Cost

The total cost of the trajectory executed by the robot.

For a navigation trajectory:

$$
P = (s_0,s_1,\ldots,s_n)
$$

The path cost is:

$$
L = \sum_{i=0}^{n-1} c(s_i,s_{i+1})
$$

Under the four-connected, uniform unit-cost movement
model:

$$
L = |P|-1
$$

Where $|P|$ represents the number of states in the
executed navigation trajectory.

Repeated visits to the same state are included in
the navigation path cost.

#### Optimal Reference Path Cost

The shortest feasible path cost computed using offline
Breadth-First Search with complete environmental
knowledge.

$$
L^* = C(P_{BFS})
$$

The BFS reference provides the theoretical minimum
navigation cost under the evaluated movement model.

#### Additional Navigation Cost

The additional number of movements executed relative
to the optimal reference path.

$$
\Delta L = L-L^*
$$

A value of zero indicates that the robot followed
a globally optimal navigation trajectory.

#### Path Suboptimality Ratio

The ratio between the actual navigation path cost
and the optimal reference path cost.

$$
Q = \frac{L}{L^*}
$$

Interpretation:

| Ratio | Interpretation |
|---|---|
| $Q = 1$ | Globally optimal navigation trajectory |
| $Q > 1$ | Additional navigation cost |
| $Q < 1$ | Invalid result under the evaluated movement model |

For successful navigation where the start and goal
coincide, the suboptimality ratio is defined as 1.

#### Path Overhead Percentage

The percentage of additional navigation cost relative
to the optimal BFS reference.

$$
O = \frac{L-L^*}{L^*} \times 100
$$

Equivalently:

$$
O = (Q-1) \times 100
$$

For successful navigation where the start and goal
coincide, path overhead is defined as zero.

Path suboptimality and path overhead are evaluated
only for successful navigation trajectories with
a valid optimal reference.

#### Planning Calls

The total number of planning operations performed
during autonomous navigation, including the initial
planning operation and all subsequent replanning
operations.

$$
K = K_{initial} + K_{replanning}
$$

#### Replanning Count

The number of planning operations performed after
the initial planning operation.

$$
N_{replans} = \max(0,K-1)
$$

This metric evaluates how frequently the robot must
revise its navigation strategy as previously unknown
obstacles are discovered.

#### Discovered Obstacles

The total number of unique obstacles discovered
through local sensing during autonomous navigation.

$$
D = |\mathcal{O}_{discovered}|
$$

Where $\mathcal{O}_{discovered}$ represents the set
of discovered obstacle cells.

### 3. Reliability and Correctness Metrics

#### Navigation Success

A binary metric indicating whether the robot
successfully reaches its designated goal.

$$
Success =
\begin{cases}
1, & \text{goal reached} \\
0, & \text{otherwise}
\end{cases}
$$

#### Overall Success Rate

The percentage of evaluated configurations in which
the algorithm successfully reaches the goal.

$$
SR_{overall} =
\frac{N_{successful}}{N_{total}} \times 100
$$

This metric includes both reachable and unreachable
environments.

#### Reachable Environment Success Rate

The percentage of BFS-reachable configurations in
which the algorithm successfully reaches the goal.

$$
SR_{reachable} =
\frac{N_{successful,reachable}}
{N_{reachable}} \times 100
$$

This metric separates algorithm reliability from
environmental reachability.

#### Termination Reason

The framework records the reason for navigation
termination, including:

- Successful goal completion
- No feasible path found
- Invalid movement
- Maximum execution steps reached

Termination information supports failure analysis
and correctness validation.

#### Navigation Path Validity

Each navigation trajectory is validated against
the ground truth environment.

Validation ensures that:

- The trajectory begins at the designated start state.
- Every executed movement is valid.
- No obstacle collisions occur.
- Successful trajectories terminate at the goal.
- Reported path costs match executed movements.
- Successful path costs are not below the optimal
  BFS reference.

### 4. Comparative Performance Metrics

Repeated A* serves as the computational performance
baseline.

D* Lite and Adaptive A* are independently compared
against Repeated A* using matched experimental
configurations.

Let:

- $B$ represent the baseline algorithm (Repeated A*).
- $A$ represent the alternative algorithm
  (D* Lite or Adaptive A*).

#### State Expansion Reduction

The percentage reduction in state expansions achieved
by an alternative algorithm relative to Repeated A*.

$$
R_E =
\left(1-\frac{E_A}{E_B}\right) \times 100
$$

Where:

- $E_B$ is the baseline state expansion count.
- $E_A$ is the alternative state expansion count.

| Reduction | Interpretation |
|---|---|
| Positive | Alternative expands fewer states |
| Zero | Both algorithms expand the same number of states |
| Negative | Alternative expands more states |

#### Priority Queue Insertion Reduction

$$
R_G =
\left(1-\frac{G_A}{G_B}\right) \times 100
$$

This metric measures the reduction in priority queue
insertions relative to the baseline.

#### Planning Speedup

The ratio between baseline planning time and
alternative planning time.

$$
S_T = \frac{T_B}{T_A}
$$

| Speedup | Interpretation |
|---|---|
| $S_T > 1$ | Alternative algorithm is faster |
| $S_T = 1$ | Equivalent planning runtime |
| $S_T < 1$ | Alternative algorithm is slower |

For example, a speedup of 2.0× indicates that the
alternative algorithm requires half the baseline
planning time.

#### Planning Time Reduction

The percentage reduction in planning time relative
to the baseline.

$$
R_T =
\left(1-\frac{T_A}{T_B}\right) \times 100
$$

Planning speedup and planning time reduction are
related but represent different quantities.

For example, a 2.0× speedup corresponds to a
50% reduction in planning time.

#### Simulation Time Reduction

The percentage reduction in total simulation time
relative to the baseline.

$$
R_{simulation} =
\left(
1-\frac{T_{simulation,A}}{T_{simulation,B}}
\right) \times 100
$$

#### Replanning Reduction

The percentage reduction in replanning operations
relative to the baseline.

$$
R_{replans} =
\left(
1-\frac{N_{replans,A}}{N_{replans,B}}
\right) \times 100
$$

The absolute difference in replanning operations
can also be expressed as:

$$
\Delta N_{replans} =
N_{replans,B}-N_{replans,A}
$$

#### Navigation Path Cost Difference

The difference in actual navigation cost between
the alternative and baseline algorithms.

$$
\Delta L_{A,B} = L_A-L_B
$$

| Difference | Interpretation |
|---|---|
| Negative | Alternative produces a shorter trajectory |
| Zero | Both trajectories have equivalent cost |
| Positive | Alternative produces a longer trajectory |

#### Navigation Path Cost Reduction

$$
R_L =
\left(1-\frac{L_A}{L_B}\right) \times 100
$$

This metric measures the percentage reduction in
executed navigation movements relative to the
baseline algorithm.

#### Planning Runtime Win Rate

The percentage of matched configurations in which
the alternative algorithm achieves a lower planning
runtime than Repeated A*.

$$
W_T =
\frac{N_{faster}}{N_{matched}} \times 100
$$

Where:

- $N_{faster}$ represents configurations in which
  the alternative algorithm is faster.
- $N_{matched}$ represents the number of matched
  successful configurations.

#### State Expansion Win Rate

The percentage of matched configurations in which
the alternative algorithm expands fewer states
than Repeated A*.

$$
W_E =
\frac{N_{fewer\ expansions}}{N_{matched}}
\times 100
$$

Ratio-based metrics require a nonzero denominator.
Configurations with undefined ratios must be handled
separately rather than interpreted as ordinary
percentage improvements.

### 5. Sensing Radius Evaluation Metrics

The sensing radius experiment evaluates the effect
of increased environmental perception using matched
configurations at different sensing radii.

Let $R_1$ and $R_3$ represent sensing radii
of 1 and 3, respectively.

#### Replanning Operations Avoided

$$
\Delta N_{replans} =
N_{replans,R_1}-N_{replans,R_3}
$$

#### Navigation Movements Saved

$$
\Delta L = L_{R_1}-L_{R_3}
$$

#### Navigation Path Cost Reduction

$$
R_{L,sensing} =
\left(
1-\frac{L_{R_3}}{L_{R_1}}
\right) \times 100
$$

#### Planning Time Reduction

$$
R_{T,sensing} =
\left(
1-\frac{T_{R_3}}{T_{R_1}}
\right) \times 100
$$

#### Relative Path Overhead Reduction

The relative reduction in mean path overhead when
increasing the sensing radius.

$$
R_O =
\left(
1-\frac{\overline{O}_{R_3}}
{\overline{O}_{R_1}}
\right) \times 100
$$

This metric is distinct from the percentage-point
difference in mean path overhead.

The absolute percentage-point reduction is:

$$
\Delta O =
\overline{O}_{R_1}-\overline{O}_{R_3}
$$

### 6. Statistical Aggregation

The framework distinguishes between repeated execution
aggregation and cross-configuration comparative
aggregation.

#### Median Runtime Across Repetitions

Each full benchmark configuration is executed three
times per algorithm.

The representative planning runtime is:

$$
\widetilde{T}_i =
\operatorname{median}
(T_{i,1},T_{i,2},T_{i,3})
$$

The same median aggregation approach is used for
simulation runtime.

Minimum and maximum planning runtimes are also
recorded across repetitions.

#### Arithmetic Mean

For a metric $X$ evaluated across $N$ configurations:

$$
\overline{X} =
\frac{1}{N}\sum_{i=1}^{N} X_i
$$

Arithmetic means are used to summarize computational
and navigation performance across experimental groups.

#### Aggregate State Expansion Reduction

The percentage reduction computed using the cumulative
state expansion counts across matched configurations.

$$
R_{E,aggregate} =
\left(
1-
\frac{\sum_{i=1}^{N} E_{A,i}}
{\sum_{i=1}^{N} E_{B,i}}
\right) \times 100
$$

This metric captures the overall reduction in
computational search effort across the evaluated
configurations.

Configurations with larger baseline expansion counts
have greater influence on this aggregate measure.

#### Mean Paired State Expansion Reduction

The arithmetic mean of the individual state expansion
reduction percentages across matched configurations.

$$
R_{E,mean} =
\frac{1}{N}
\sum_{i=1}^{N}
\left(
1-\frac{E_{A,i}}{E_{B,i}}
\right) \times 100
$$

Unlike aggregate reduction, this metric assigns
equal weight to each matched configuration.

#### Aggregate Planning Speedup

The ratio between cumulative baseline and alternative
planning runtimes across matched configurations.

$$
S_{aggregate} =
\frac{\sum_{i=1}^{N}\widetilde{T}_{B,i}}
{\sum_{i=1}^{N}\widetilde{T}_{A,i}}
$$

This metric represents the overall computational
runtime advantage across the evaluated configurations,
using the representative median runtime of each
configuration.

#### Mean Paired Planning Speedup

The arithmetic mean of the individual planning
speedup ratios.

$$
S_{mean} =
\frac{1}{N}
\sum_{i=1}^{N}
\frac{\widetilde{T}_{B,i}}
{\widetilde{T}_{A,i}}
$$

#### Median Paired Planning Speedup

The median of the individual planning speedup ratios
across matched configurations.

$$
S_{median} =
\operatorname{median}_{i=1}^{N}
\left(
\frac{\widetilde{T}_{B,i}}
{\widetilde{T}_{A,i}}
\right)
$$

Median paired speedup provides a representative
measure of configuration-level performance while
reducing the influence of extreme speedup values.

#### Mean Path Overhead

The arithmetic mean of individual path overhead
percentages across successful configurations.

$$
\overline{O} =
\frac{100}{N}
\sum_{i=1}^{N}
\frac{L_i-L_i^*}{L_i^*}
$$

Successful zero-cost configurations contribute
zero path overhead.

Mean path overhead is not equivalent to computing
path overhead from the mean navigation cost and
mean optimal reference cost.

### 7. Evaluation Metrics Summary

| Category | Metric | Unit | Preferred Direction |
|---|---|---|---|
| Computational | State expansions | Count | Lower |
| Computational | Generated nodes | Count | Lower |
| Computational | Total planning time | Milliseconds | Lower |
| Computational | Average planning time | Milliseconds | Lower |
| Computational | Total simulation time | Milliseconds | Lower |
| Navigation | Path cost | Movements | Lower |
| Navigation | Optimal reference cost | Movements | Reference |
| Navigation | Additional navigation cost | Movements | Lower |
| Navigation | Path suboptimality | Ratio | Closer to 1 |
| Navigation | Path overhead | Percentage | Lower |
| Navigation | Planning calls | Count | Lower |
| Navigation | Replanning count | Count | Lower |
| Perception | Discovered obstacles | Count | Context-dependent |
| Reliability | Overall success rate | Percentage | Higher |
| Reliability | Reachable success rate | Percentage | Higher |
| Reliability | Path validity | Boolean | Valid |
| Comparative | State expansion reduction | Percentage | Higher |
| Comparative | Priority queue insertion reduction | Percentage | Higher |
| Comparative | Planning speedup | Ratio | Higher |
| Comparative | Planning time reduction | Percentage | Higher |
| Comparative | Simulation time reduction | Percentage | Higher |
| Comparative | Replanning reduction | Percentage | Higher |
| Comparative | Navigation path cost reduction | Percentage | Higher |
| Comparative | Planning runtime win rate | Percentage | Higher |
| Comparative | State expansion win rate | Percentage | Higher |
| Sensing | Replanning operations avoided | Count | Higher |
| Sensing | Navigation movements saved | Count | Higher |
| Sensing | Relative path overhead reduction | Percentage | Higher |

### 8. Metric Interpretation

No individual metric provides a complete assessment
of autonomous navigation performance.

An algorithm may achieve fewer state expansions
without achieving a proportional reduction in
planning runtime because of differences in internal
data structures, priority queue operations, and
algorithm-specific bookkeeping.

Similarly, increased environmental perception may
improve navigation path quality without necessarily
reducing computational planning time.

The evaluation therefore considers computational
efficiency, navigation quality, and reliability
collectively.

Aggregate reduction, mean paired reduction, aggregate
speedup, mean paired speedup, and median paired
speedup are reported as distinct statistical measures
and are not used interchangeably.

The reported statistical summaries are descriptive
and do not constitute formal statistical significance
testing.

---

## Experimental Results

The experimental evaluation compares Repeated A*, D* Lite,
and Adaptive A* across 240 benchmark configurations,
2,160 experimental executions, and 720 aggregated
result records.

The results are organized into three primary experimental
studies:

- Synthetic scalability analysis
- Sensing radius analysis
- External Moving AI benchmark analysis

### Key Research Findings

| Research Finding | Result |
|---|---:|
| D* Lite aggregate expansion reduction on external benchmarks | 96.08% |
| D* Lite aggregate planning speedup on external benchmarks | 6.28× |
| D* Lite aggregate planning speedup at scenario bucket 100 | 8.30× |
| D* Lite mean expansion reduction on 100×100 synthetic grids | 88.81% |
| D* Lite median planning speedup on 100×100 synthetic grids | 3.56× |
| Relative reduction in mean path overhead from sensing radius 1 to 3 | Approximately 49% |
| Success rate across BFS-reachable configurations | 100% |
| Automated correctness tests passed | 164 |

---

### 1. Synthetic Scalability Results

The scalability experiment evaluates computational
performance across increasing grid dimensions and
obstacle densities.

| Experimental Parameter | Value |
|---|---:|
| Benchmark configurations | 60 |
| Experimental executions | 540 |
| Aggregated result records | 180 |
| Reachable environments | 48 |
| Unreachable environments | 12 |
| Overall navigation success rate per algorithm | 80% |
| Reachable environment success rate per algorithm | 100% |

All three algorithms successfully reached the goal
in every BFS-reachable environment.

#### State Expansion Analysis

![Scalability - State Expansions](results/plots/04_scalability_expansions.png)

D* Lite demonstrates increasingly substantial reductions
in state expansions as environment dimensions increase.

Repeated A* repeatedly explores portions of the environment
that may have already been processed during previous
planning operations.

D* Lite reduces this redundant computation by retaining
and incrementally repairing previous search information.

Adaptive A* demonstrates comparatively limited reductions
in state expansions under the evaluated conditions.

#### Planning Runtime Analysis

![Scalability - Planning Runtime](results/plots/05_scalability_runtime.png)

Although D* Lite reduces state expansions across the
evaluated grid dimensions on average, these reductions
do not always translate into faster planning.

For smaller environments, the additional bookkeeping
and priority queue operations associated with incremental
search can outweigh the computational savings.

As environment dimensions increase, the benefits of
incremental search become more substantial.

#### Comparative Scalability Performance

| Grid Dimensions | D* Lite Expansion Reduction | D* Lite Speedup | Adaptive A* Expansion Reduction | Adaptive A* Speedup |
|---|---:|---:|---:|---:|
| 10×10 | 35.09% | 0.44× | 0.39% | 0.98× |
| 25×25 | 59.43% | 0.68× | 0.04% | 0.97× |
| 50×50 | 80.53% | 1.60× | 0.02% | 0.99× |
| 100×100 | 88.81% | 3.56× | 1.11% | 0.99× |

Expansion reduction represents mean paired reduction.

Planning speedup represents median paired speedup.

All comparisons are relative to Repeated A* and are
computed using matched successful configurations.

#### State Expansion Reduction

![Scalability - Expansion Reduction](results/plots/06_scalability_expansion_reduction.png)

#### Planning Speedup

![Scalability - Planning Speedup](results/plots/07_scalability_speedup.png)

On 100×100 environments, D* Lite achieves:

- 88.81% mean paired state expansion reduction.
- 3.56× median paired planning speedup.
- 5.74× median paired planning speedup for environments
  with 30% obstacle density.

The observed median planning performance transitions
from favoring Repeated A* on 10×10 and 25×25 grids
to favoring D* Lite on 50×50 and 100×100 grids.

This observation does not establish a universal
crossover threshold, as performance depends on
environment structure, obstacle distribution,
implementation details, and computational hardware.

#### Navigation Path Quality

![Scalability - Navigation Path Quality](results/plots/08_scalability_path_quality.png)

The scalability results demonstrate that computational
search efficiency and navigation path quality are
distinct evaluation dimensions.

D* Lite achieves substantial computational savings
without an observed reduction in reachable-goal
success.

---

### 2. Sensing Radius Results

The sensing radius experiment evaluates the impact
of increased environmental perception on autonomous
navigation performance.

| Experimental Parameter | Value |
|---|---:|
| Unique underlying environments | 45 |
| Sensing radii | 1, 2, 3 |
| Benchmark configurations | 135 |
| Experimental executions | 1,215 |
| Aggregated result records | 405 |
| Reachable underlying environments | 37 |
| Reachable environment success rate | 100% |

#### Sensing Coverage

| Sensing Radius | Maximum Observable Cells | Relative Coverage |
|---:|---:|---:|
| 1 | 5 | 1.0× |
| 2 | 13 | 2.6× |
| 3 | 25 | 5.0× |

Increasing the sensing radius allows the robot to
discover obstacles earlier and incorporate additional
environmental information into its planning decisions.

#### Computational Performance

![Sensing Radius - State Expansions](results/plots/09_sensing_expansions.png)

![Sensing Radius - Planning Runtime](results/plots/10_sensing_runtime.png)

Increased sensing coverage does not necessarily
produce a proportional reduction in computational
planning effort.

The additional environmental information can alter
planned paths, replanning requirements, and the
number of states processed during search.

#### Replanning Frequency

![Sensing Radius - Replanning Frequency](results/plots/11_sensing_replanning.png)

| Sensing Radius | Repeated A* | D* Lite | Adaptive A* |
|---:|---:|---:|---:|
| 1 | 31.7 | 31.6 | 31.5 |
| 2 | 28.4 | 26.9 | 28.5 |
| 3 | 25.9 | 25.7 | 26.0 |

Values represent mean replanning counts across
successful configurations.

All three algorithms demonstrate a reduction in
average replanning frequency as sensing radius
increases.

#### Navigation Path Cost

![Sensing Radius - Navigation Path Cost](results/plots/12_sensing_path_cost.png)

Greater environmental perception reduces unnecessary
navigation movements by allowing the robot to identify
obstacles earlier and avoid some inefficient detours.

#### Navigation Path Overhead

![Sensing Radius - Navigation Path Quality](results/plots/13_sensing_path_quality.png)

| Sensing Radius | Repeated A* | D* Lite | Adaptive A* |
|---:|---:|---:|---:|
| 1 | 37.4% | 37.3% | 37.3% |
| 2 | 25.1% | 22.3% | 25.2% |
| 3 | 19.0% | 18.9% | 19.0% |

Values represent mean navigation path overhead relative
to the offline BFS optimal path reference.

Increasing the sensing radius from 1 to 3 reduces
mean path overhead by approximately 49% across
all three algorithms.

This represents a relative reduction in path overhead,
rather than a 49-percentage-point reduction or a
49% reduction in total navigation path cost.

#### Paired Comparison: Sensing Radius 1 vs. 3

| Metric | Repeated A* | D* Lite | Adaptive A* |
|---|---:|---:|---:|
| Mean replanning operations avoided | 5.76 | 5.89 | 5.54 |
| Mean navigation movements saved | 28.00 | 27.95 | 27.73 |
| Mean paired path cost reduction | 10.14% | 10.13% | 10.07% |
| Mean paired planning time reduction | 5.81% | -0.98% | 5.27% |

The results indicate that increasing sensing radius
from 1 to 3 saves approximately 28 navigation
movements per successful configuration on average.

The negative planning time reduction observed for
D* Lite indicates a small increase in mean paired
planning runtime despite improved navigation quality.

#### Overall Simulation Runtime

![Sensing Radius - Simulation Runtime](results/plots/14_sensing_simulation_time.png)

#### Obstacle Discovery

![Sensing Radius - Obstacle Discovery](results/plots/15_sensing_obstacle_discovery.png)

#### Sensing Radius Research Findings

- Increased sensing coverage improves mean navigation
  path quality across all three algorithms.
- Greater environmental perception reduces average
  replanning frequency.
- Increasing sensing radius from 1 to 3 reduces
  mean path overhead by approximately 49%.
- Navigation improvements do not necessarily produce
  equivalent computational runtime improvements.
- All three algorithms maintain 100% success across
  BFS-reachable configurations.

---

### 3. External Moving AI Benchmark Results

The external benchmark evaluates the algorithms
using standardized large-scale random grid environments
from the Moving AI Lab.

| Experimental Parameter | Value |
|---|---:|
| Grid dimensions | 512×512 |
| Cells per environment | 262,144 |
| Benchmark maps | 9 |
| Navigation problems | 45 |
| Experimental executions | 405 |
| Aggregated result records | 135 |
| Reachable navigation problems | 45 |
| Navigation success rate | 100% |

#### Overall Computational Performance

| Metric | Repeated A* | D* Lite | Adaptive A* |
|---|---:|---:|---:|
| Mean state expansions | 433,295 | 17,006 | 428,486 |
| Mean planning runtime (ms) | 2,925.58 | 465.55 | 3,083.37 |
| Aggregate expansion reduction | Baseline | 96.08% | 1.11% |
| Aggregate planning speedup | 1.00× | 6.28× | 0.95× |

Mean state expansion counts are rounded to the
nearest whole number.

Mean planning runtimes are computed across the
representative per-configuration median runtimes.

#### Mean State Expansions

![External Benchmark - State Expansions](results/plots/16_external_expansions.png)

D* Lite achieves a 96.08% aggregate reduction in
state expansions relative to Repeated A*.

This demonstrates the effectiveness of incremental
search repair in the evaluated large-scale,
partially unknown environments.

Adaptive A* achieves a comparatively modest aggregate
state expansion reduction of approximately 1.11%.

#### Mean Planning Runtime

![External Benchmark - Planning Runtime](results/plots/17_external_runtime.png)

D* Lite achieves a 6.28× aggregate planning speedup
relative to Repeated A*.

This corresponds to approximately an 84.09% reduction
in aggregate planning runtime.

Adaptive A* remains close to Repeated A* in
computational search effort but exhibits a slightly
higher aggregate planning runtime.

#### Performance Across Scenario Difficulty

![External Benchmark - Difficulty Speedup](results/plots/18_external_difficulty_speedup.png)

| Scenario Bucket | D* Lite Aggregate Speedup | Adaptive A* Aggregate Speedup |
|---:|---:|---:|
| 10 | 0.74× | 0.97× |
| 25 | 1.67× | 0.97× |
| 50 | 2.65× | 0.97× |
| 75 | 4.82× | 0.96× |
| 100 | 8.30× | 0.94× |

D* Lite demonstrates an increasing aggregate
planning advantage across the evaluated scenario
buckets.

For the smallest tested scenario bucket, Repeated A*
remains computationally faster in aggregate.

For the highest tested scenario bucket, D* Lite
achieves an aggregate planning speedup of 8.30×.

Scenario buckets represent ranges of benchmark
reference path lengths and are used as a proxy
for navigation problem difficulty.

#### State Expansion Reduction Across Scenario Difficulty

![External Benchmark - Difficulty Expansion Reduction](results/plots/19_external_difficulty_reduction.png)

D* Lite demonstrates substantial reductions in
computational search effort across the evaluated
scenario buckets.

The benefit of incremental search becomes particularly
pronounced for navigation problems involving longer
reference paths and substantial repeated search effort.

#### Performance Across Obstacle Densities

![External Benchmark - Density Expansion Reduction](results/plots/20_external_density_reduction.png)

![External Benchmark - Density Planning Speedup](results/plots/21_external_density_speedup.png)

The obstacle density analysis evaluates how increasing
environmental complexity influences the effectiveness
of search information reuse.

D* Lite demonstrates greater aggregate computational
advantages at higher obstacle densities in the
evaluated external benchmark maps.

These observations are specific to the selected
random maps and navigation scenarios.

#### Navigation Quality and Reliability

![External Benchmark - Navigation Path Quality](results/plots/22_external_path_quality.png)

| Algorithm | Mean Navigation Path Cost | Mean Path Overhead |
|---|---:|---:|
| Full-knowledge BFS | 245.69 | 0.00% |
| Repeated A* | 342.09 | 38.79% |
| D* Lite | 340.44 | 38.34% |
| Adaptive A* | 341.02 | 38.40% |

All three algorithms successfully reached all
45 designated goals.

Despite substantial differences in computational
efficiency, the algorithms produced comparable
mean navigation path costs and path overhead.

The results indicate that D* Lite achieves significant
computational savings without an observed loss
of navigation quality or reliability.

The reported mean path overhead represents the
arithmetic mean of individual scenario-level
overhead percentages.

It is not calculated directly from the mean
navigation path cost and mean BFS reference cost.

#### Planning Runtime Wins

![External Benchmark - Runtime Wins](results/plots/23_external_runtime_wins.png)

Runtime win analysis evaluates how frequently an
alternative algorithm achieves a lower planning
runtime than Repeated A* across matched scenarios.

This complements aggregate speedup measurements
by examining configuration-level performance.

#### Computational Performance Distribution

![External Benchmark - Performance Distribution](results/plots/24_external_performance_distribution.png)

The performance distribution illustrates the
relationship between state expansion reduction
and planning speedup across individual benchmark
configurations.

Fewer state expansions do not necessarily guarantee
faster planning because the computational cost
of processing a state differs between algorithms.

---

### 4. Overall Navigation Reliability

| Experiment | Total Configurations | Reachable Configurations | Overall Success Rate | Reachable Success Rate |
|---|---:|---:|---:|---:|
| Scalability | 60 | 48 | 80.00% | 100% |
| Sensing radius | 135 | 111 | 82.22% | 100% |
| External benchmark | 45 | 45 | 100.00% | 100% |
| **Total** | **240** | **204** | **85.00%** | **100%** |

The success rates apply equally to all three
evaluated algorithms.

The sensing radius experiment contains 37 reachable
underlying environments evaluated at three sensing
radii, resulting in 111 reachable configurations.

The 204 reachable configurations correspond to
1,836 successful experimental executions across
three algorithms and three repetitions.

The remaining 36 configurations are unreachable
under the ground truth movement model.

Unreachable configurations are retained in the
reliability analysis but excluded from performance
comparisons requiring successful navigation.

The results demonstrate that none of the three
algorithms failed to reach a BFS-reachable goal
within the evaluated benchmark configurations.

---

### 5. Comparative Research Findings

#### Finding 1: Incremental Search Improves Computational Scalability

D* Lite demonstrates substantial computational
advantages as grid dimensions, obstacle densities,
and reference path lengths increase in the
evaluated experiments.

Its ability to retain and repair previous search
information reduces redundant state expansions.

The largest observed aggregate computational
advantages occur in the external 512×512
benchmark environments.

#### Finding 2: Algorithm Efficiency Is Workload-Dependent

Repeated A* remains competitive for smaller
navigation problems.

The additional bookkeeping required by incremental
search can outweigh its computational benefits
when the underlying search problem is relatively
small.

Consequently, D* Lite should not be interpreted
as universally faster than Repeated A*.

#### Finding 3: Heuristic Reuse Provides Limited Improvement Under the Evaluated Conditions

Adaptive A* retains learned heuristic estimates
across successive planning operations.

However, its computational performance remains
close to Repeated A* across the evaluated
benchmark configurations.

The results suggest that heuristic reuse alone
provides limited improvement under the selected
environmental assumptions, replanning conditions,
and navigation workloads.

This finding does not imply that Adaptive A*
is ineffective in other problem domains or
experimental configurations.

#### Finding 4: Environmental Perception Improves Navigation Quality

Increasing the sensing radius enables earlier
obstacle discovery and more informed navigation
decisions.

Across all three algorithms, increased sensing
coverage reduces mean path overhead, unnecessary
navigation movements, and replanning frequency.

However, improved environmental perception does
not necessarily produce equivalent improvements
in computational runtime.

#### Finding 5: Computational Efficiency and Navigation Quality Are Distinct

D* Lite achieves substantial reductions in
computational search effort while maintaining
comparable navigation path costs and reachable-goal
success rates.

An algorithm's computational efficiency should
therefore be evaluated independently from the
quality of its executed navigation trajectory.

#### Finding 6: All Three Algorithms Demonstrate Reliable Navigation

All three algorithms achieve 100% navigation
success across BFS-reachable benchmark
configurations.

This establishes consistent observed navigation
reliability within the evaluated simulation
conditions.

---

### 6. Research Question Evaluation

The primary research question is:

> Can reusing previous search information improve autonomous
> navigation efficiency compared with repeated heuristic search
> in partially unknown environments?

The experimental results support the effectiveness
of search information reuse, particularly through
incremental search repair.

D* Lite demonstrates substantial computational
improvements across larger and more demanding
navigation problems while maintaining comparable
navigation quality and reliability.

Adaptive A* demonstrates that retaining learned
heuristic information does not necessarily produce
the same computational advantages as retaining
and repairing previous search solutions.

The sensing radius experiment further demonstrates
that effective environmental perception plays an
important role in reducing unnecessary navigation
movements and replanning operations.

Together, these findings suggest that efficient
autonomous navigation benefits from both reusable
search computation and effective environmental
perception.

### 7. Experimental Result Interpretation

The reported results represent empirical observations
under the specific simulation assumptions, benchmark
datasets, algorithm implementations, and experimental
configurations used in this study.

The results should not be interpreted as universal
performance guarantees for all autonomous navigation
environments.

Runtime measurements are hardware-dependent, and
the statistical summaries are descriptive rather
than formal statistical significance tests.

The complete experimental data and generated
research visualizations are available in:

- [Experimental Metrics](results/metrics/)
- [Research Visualizations](results/plots/)

The numerical summaries are based on the final
project presentation and remain subject to final
verification against the original experimental
CSV files.

---

## Visualizations and Animations

The project includes a comprehensive visualization
framework designed to illustrate autonomous navigation
behavior, computational performance, environmental
perception, and comparative experimental results.

The visualization collection consists of:

- 24 static research visualizations.
- 3 animated autonomous navigation demonstrations.
- 27 generated visualization outputs in total.

All visualization outputs are stored in:

[results/plots/](results/plots/)

Static research plots are generated using Matplotlib
and exported as high-resolution PNG images.

Navigation animations are generated using Matplotlib
and Pillow and exported as animated GIF files.

### 1. Visualization Design

A consistent color scheme is maintained across
comparative research visualizations.

| Algorithm | Color | Hexadecimal |
|---|---|---|
| Repeated A* | Blue | `#2563EB` |
| D* Lite | Teal | `#0D9488` |
| Adaptive A* | Purple | `#7C3AED` |

The visualization framework uses consistent algorithm
identification, descriptive titles, axis labels,
legends, and measurement units.

Logarithmic scales are used where appropriate to
illustrate performance differences across environments
with substantially different computational workloads.

### 2. Environment and Navigation Visualizations

#### Environment and Robot Knowledge

![Environment and Robot Knowledge](results/plots/01_environment_and_robot_knowledge.png)

Illustrates the distinction between the ground truth
environment and the robot's initial environmental
knowledge obtained through local sensing.

#### Navigation Path Comparison

![Navigation Path Comparison](results/plots/02_navigation_comparison.png)

Compares the navigation trajectories generated by
Repeated A*, D* Lite, and Adaptive A* within the
same demonstration environment.

#### Final Environmental Knowledge

![Final Environmental Knowledge](results/plots/03_final_knowledge_comparison.png)

Illustrates the environmental knowledge accumulated
by each robot during autonomous navigation.

The visualization highlights the distinction between
observed free cells, discovered obstacles, and
remaining unknown regions.

### 3. Research Visualization Catalog

#### Environment and Navigation

| ID | Visualization |
|---|---|
| 01 | [Environment and Robot Knowledge](results/plots/01_environment_and_robot_knowledge.png) |
| 02 | [Navigation Path Comparison](results/plots/02_navigation_comparison.png) |
| 03 | [Final Environmental Knowledge](results/plots/03_final_knowledge_comparison.png) |

#### Synthetic Scalability

| ID | Visualization |
|---|---|
| 04 | [State Expansions](results/plots/04_scalability_expansions.png) |
| 05 | [Planning Runtime](results/plots/05_scalability_runtime.png) |
| 06 | [State Expansion Reduction](results/plots/06_scalability_expansion_reduction.png) |
| 07 | [Planning Speedup](results/plots/07_scalability_speedup.png) |
| 08 | [Navigation Path Quality](results/plots/08_scalability_path_quality.png) |

#### Sensing Radius

| ID | Visualization |
|---|---|
| 09 | [State Expansions](results/plots/09_sensing_expansions.png) |
| 10 | [Planning Runtime](results/plots/10_sensing_runtime.png) |
| 11 | [Replanning Frequency](results/plots/11_sensing_replanning.png) |
| 12 | [Navigation Path Cost](results/plots/12_sensing_path_cost.png) |
| 13 | [Navigation Path Quality](results/plots/13_sensing_path_quality.png) |
| 14 | [Overall Simulation Runtime](results/plots/14_sensing_simulation_time.png) |
| 15 | [Obstacle Discovery](results/plots/15_sensing_obstacle_discovery.png) |

#### External Moving AI Benchmark

| ID | Visualization |
|---|---|
| 16 | [Mean State Expansions](results/plots/16_external_expansions.png) |
| 17 | [Mean Planning Runtime](results/plots/17_external_runtime.png) |
| 18 | [Planning Speedup by Scenario Difficulty](results/plots/18_external_difficulty_speedup.png) |
| 19 | [Expansion Reduction by Scenario Difficulty](results/plots/19_external_difficulty_reduction.png) |
| 20 | [Expansion Reduction by Obstacle Density](results/plots/20_external_density_reduction.png) |
| 21 | [Planning Speedup by Obstacle Density](results/plots/21_external_density_speedup.png) |
| 22 | [Navigation Path Quality](results/plots/22_external_path_quality.png) |
| 23 | [Planning Runtime Wins](results/plots/23_external_runtime_wins.png) |
| 24 | [Computational Performance Distribution](results/plots/24_external_performance_distribution.png) |

### 4. Autonomous Navigation Animations

The framework includes animated demonstrations of all
three autonomous navigation algorithms operating
within the same partially unknown environment.

Each animation illustrates:

- The ground truth environment.
- The robot's progressively acquired environmental knowledge.
- The robot's current position.
- The designated goal position.
- Local sensing coverage.
- Newly discovered obstacles.
- The current planned navigation path.
- The executed navigation trajectory.
- Replanning operations.
- Cumulative state expansions.
- Navigation progress and goal-reaching status.

#### Repeated A* Navigation

![Repeated A* Navigation](results/plots/25_repeated_astar_navigation.gif)

Repeated A* performs a fresh heuristic search whenever
the remaining planned path becomes invalid.

The animation illustrates how previously unknown
obstacles trigger replanning and repeated search
operations.

#### D* Lite Navigation

![D* Lite Navigation](results/plots/26_dstar_lite_navigation.gif)

D* Lite retains previous search information and
incrementally repairs its search solution when
newly discovered obstacles invalidate the
remaining planned path.

The animation demonstrates how incremental search
can reduce cumulative state expansions while
maintaining successful autonomous navigation.

#### Adaptive A* Navigation

![Adaptive A* Navigation](results/plots/27_adaptive_astar_navigation.gif)

Adaptive A* performs fresh heuristic searches while
retaining learned heuristic estimates from previous
successful planning operations.

The animation illustrates autonomous navigation
using adaptive heuristic information across
successive replanning operations.

### 5. Animated Demonstration Configuration

All three animations use the same demonstration
environment and navigation constraints.

| Parameter | Value |
|---|---|
| Environment dimensions | 10×10 |
| Total environment cells | 100 |
| Obstacle cells | 17 |
| Obstacle density | 17% |
| Start position | (0, 0) |
| Goal position | (9, 9) |
| Sensing radius | 1 |
| Movement model | Four-connected |
| Movement cost | Uniform unit cost |
| Unknown cells | Initially traversable |
| Animation frames per algorithm | 23 |
| Frame duration | 500 milliseconds |

The animations represent individual illustrative
navigation executions rather than aggregated
benchmark results.

### 6. Animated Demonstration Results

| Metric | Repeated A* | D* Lite | Adaptive A* |
|---|---:|---:|---:|
| Goal reached | Yes | Yes | Yes |
| Navigation path cost | 22 | 22 | 22 |
| Planning calls | 7 | 7 | 7 |
| Replanning operations | 6 | 6 | 6 |
| Discovered obstacles | 11 | 11 | 11 |
| Cumulative state expansions | 389 | 114 | 389 |
| Priority queue insertions | 470 | 213 | 470 |

Although all three algorithms execute navigation
trajectories with the same path cost and replanning
frequency in this demonstration, their computational
search effort differs substantially.

D* Lite achieves a state expansion reduction of:

$$
R_E =
\left(1-\frac{114}{389}\right)\times100
= 70.69\%
$$

D* Lite also achieves a priority queue insertion
reduction of:

$$
R_G =
\left(1-\frac{213}{470}\right)\times100
= 54.68\%
$$

These results illustrate the computational benefits
of incremental search repair within the selected
demonstration environment.

Adaptive A* performs the same number of state
expansions as Repeated A* in this particular
demonstration.

This observation illustrates that retaining heuristic
information does not necessarily reduce search
effort for every navigation problem.

### 7. Visualization Generation

#### Generate Environment Visualizations

```bash
python main.py --experiment demo
```

#### Generate Navigation Comparison Visualizations

```bash
python main.py --experiment navigation
```

#### Generate All Static Research Visualizations

```bash
python main.py --experiment visualize
```

This operation generates all 24 static visualizations
using the demonstration environment and existing
experimental result CSV files.

#### Generate All Navigation Animations

```bash
python main.py --experiment animation
```

This operation generates all three animated
navigation demonstrations.

### 8. Individual Visualization Scripts

The visualization scripts can also be executed
independently.

```bash
python demo_visualization.py

python demo_navigation_comparison.py

python demo_scalability_plots.py

python demo_sensing_plots.py

python demo_external_plots.py

python demo_animation.py
```

This allows individual visualization categories
to be regenerated without executing the complete
visualization workflow.

### 9. Smoke-Test Visualizations

The benchmark visualization scripts support
visualizing reduced smoke-test benchmark results.

```bash
python demo_scalability_plots.py --smoke-test

python demo_sensing_plots.py --smoke-test

python demo_external_plots.py --smoke-test
```

Smoke-test benchmark results must be generated
before executing the corresponding visualization
scripts.

Smoke-test visualizations are stored separately in:

```text
results/plots/smoke/
```

This prevents smoke-test visualizations from
overwriting the full research visualizations.

### 10. Headless Visualization Support

The centralized command-line interface supports
headless visualization and animation generation
using the Matplotlib Agg backend.

This enables visualization generation in
environments without an interactive graphical
display, including:

- Remote development environments.
- Cloud-based computational environments.
- Automated testing environments.
- Continuous integration pipelines.
- Command-line research workflows.

Individual visualization scripts can also be
executed using a headless backend.

For macOS and Linux:

```bash
MPLBACKEND=Agg python demo_scalability_plots.py
```

For Windows PowerShell:

```powershell
$env:MPLBACKEND = "Agg"
python demo_scalability_plots.py
```

### 11. Visualization Reproducibility

The visualization framework separates experimental
execution from research visualization generation.

Benchmark visualizations are generated using
previously recorded experimental CSV files,
allowing researchers to reproduce figures without
rerunning the complete experimental evaluation.

The static research plots are exported at
300 DPI for use in research papers, presentations,
posters, and technical documentation.

The animated demonstrations provide complementary
qualitative insights into algorithm behavior,
while the benchmark results provide quantitative
performance measurements.

Animation frame duration is configured for visual
interpretation and does not represent the measured
computational runtime of the planning algorithms.

The complete visualization collection supports
both technical interpretation of autonomous
navigation behavior and communication of the
experimental research findings.

---

## Correctness Testing

The project includes a comprehensive automated testing
framework designed to validate the correctness,
consistency, and reliability of the autonomous
navigation framework and its individual components.

The test suite is implemented using Pytest and covers
environment representation, robot perception, movement,
heuristic search, incremental replanning, adaptive
heuristic learning, and autonomous navigation.

### 1. Testing Summary

| Testing Metric | Result |
|---|---:|
| Total automated test cases | 164 |
| Passed | 164 |
| Failed | 0 |
| Test pass rate | 100% |
| Testing framework | Pytest |

All 164 automated test cases passed successfully
in the project development environment.

### 2. Environment Validation

Environment-level tests validate the fundamental
operations required by the autonomous navigation
framework.

Testing includes:

- Grid initialization and representation.
- Environment boundary validation.
- Free and blocked cell identification.
- Obstacle addition and removal.
- Adjacent state identification.
- Traversable neighboring state identification.
- Valid and invalid transition costs.
- Four-connected movement constraints.
- Uniform unit-cost movement behavior.

These tests establish the correctness of the
environment representation shared by all three
planning algorithms.

### 3. Robot and Sensing Validation

Robot-level tests validate environmental perception,
knowledge representation, and autonomous movement.

Testing includes:

- Robot initialization.
- Start and goal position validation.
- Sensing radius validation.
- Initial environmental knowledge representation.
- Local obstacle discovery.
- Knowledge map updates.
- Planning map updates.
- Identification of newly changed planning cells.
- Valid movement execution.
- Prevention of invalid movements.
- Prevention of obstacle collisions.
- Navigation trajectory recording.
- Navigation path cost calculation.

These tests ensure that the robot acquires and
uses environmental information consistently without
providing complete ground truth information to
the planning algorithms.

### 4. Repeated A* Correctness

A* search tests validate the correctness of
forward heuristic search and its integration
into autonomous navigation.

Testing includes:

- Manhattan distance heuristic calculation.
- Successful path discovery.
- Path reconstruction.
- Optimal path cost validation.
- Obstacle avoidance.
- Start-equals-goal scenarios.
- Unreachable goal scenarios.
- Replanning after obstacle discovery.
- Navigation across randomized environments.

The computed path costs are validated against
an independent BFS optimal path reference under
the same movement constraints.

### 5. D* Lite Correctness

D* Lite tests validate incremental search behavior,
persistent search information, and path repair.

Testing focuses on:

- Initial path planning.
- Cost-to-go estimation.
- Incremental search after obstacle discovery.
- Updating affected states.
- Movement of the current start position.
- Path extraction.
- Repeated replanning.
- Optimal path cost validation.
- Unreachable goal handling.
- Autonomous navigation across randomized environments.

The validation process examines whether D* Lite
produces correct navigation solutions while
retaining and repairing previous search information.

### 6. Adaptive A* Correctness

Adaptive A* tests validate both conventional A*
search behavior and the additional heuristic
learning mechanism.

Testing includes:

- Initial search correctness.
- Optimal path cost validation.
- Comparison against conventional A*.
- Heuristic cache initialization.
- Heuristic learning after successful searches.
- Heuristic persistence across planning calls.
- Heuristic admissibility.
- Heuristic consistency.
- Replanning after obstacle discovery.
- Navigation from changing start positions.
- Heuristic cache reset when the goal changes.
- Preservation of learned information after
  unsuccessful searches.
- Explicit planner reset.
- Start-equals-goal scenarios.
- Unreachable goal scenarios.
- Randomized autonomous navigation.

The Adaptive A* implementation introduces 77
additional automated test cases.

| Test Suite | Test Cases |
|---|---:|
| Existing framework, A*, and D* Lite tests | 87 |
| Additional Adaptive A* tests | 77 |
| **Total** | **164** |

#### Heuristic Learning Validation

Adaptive A* updates heuristic estimates using:

$$
h_{new}(s) = g(s_{goal}) - g(s)
$$

The test suite verifies that learned heuristic
values are retained and reused during subsequent
planning operations.

A controlled obstacle configuration is used
to demonstrate heuristic improvement.

| Metric | Value |
|---|---:|
| Initial Manhattan heuristic | 4 |
| Optimal path cost | 12 |
| Accumulated cost at start state | 0 |
| Updated heuristic | 12 |

The updated heuristic is calculated as:

$$
h_{new}(s_{start}) = 12-0 = 12
$$

This demonstrates how Adaptive A* can improve
an initially underestimated heuristic using
information obtained during a successful search.

#### Heuristic Admissibility

The learned heuristic must not overestimate
the true optimal remaining path cost.

$$
h(s) \leq h^*(s)
$$

Where $h^*(s)$ represents the optimal remaining
path cost from state $s$ to the goal.

#### Heuristic Consistency

For valid transitions between neighboring states:

$$
h(s) \leq c(s,s') + h(s')
$$

The test suite evaluates these properties under
the assumptions of a fixed goal, a consistent
initial heuristic, and nondecreasing edge costs.

### 7. Randomized Correctness Testing

Randomized testing complements deterministic
test scenarios by evaluating algorithm behavior
across different obstacle configurations.

Randomized tests help identify potential issues
that may not be exposed by manually constructed
environments.

The validation process examines:

- Path existence.
- Optimal path cost.
- Navigation trajectory validity.
- Obstacle avoidance.
- Replanning correctness.
- Reachable and unreachable goal handling.
- Consistency with independent reference algorithms.

Deterministic random seeds support reproducibility
of the randomized test configurations.

### 8. BFS-Based Correctness Validation

Breadth-First Search serves as an independent
reference algorithm for correctness validation
under the uniform unit-cost movement model.

For a fully specified planning map, the optimal
path cost returned by a planning algorithm
can be compared against the BFS reference.

$$
L_{planner} = L_{BFS}
$$

This equality is expected when both algorithms
operate on the same map, start position, goal
position, and movement constraints, and an
optimal path exists.

For complete autonomous navigation in partially
unknown environments:

$$
L_{navigation} \geq L_{BFS}
$$

In this case, BFS operates with complete ground
truth information, while the autonomous robot
operates with progressively acquired environmental
knowledge.

The distinction between planning optimality and
complete navigation trajectory optimality is
essential for correctness evaluation.

### 9. Autonomous Navigation Integration Testing

Integration tests evaluate the interaction between
the environment, robot, sensing mechanism,
planning algorithms, and navigation simulator.

The complete navigation cycle is validated:

```mermaid
flowchart TD
    A["Initialize Environment and Robot"]
    A --> B["Sense and Update Environmental Knowledge"]
    B --> C["Execute Planning Algorithm"]
    C --> D["Validate Planned Path"]
    D --> E["Execute Robot Movement"]
    E --> F{"Goal reached or termination?"}
    F -->|No| B
    F -->|Yes| G["Validate Navigation Result"]
    G --> H["Compare Against BFS Reference"]
```

Integration testing ensures that individually
correct components operate together consistently
within the autonomous navigation framework.

### 10. Benchmark-Level Validation

In addition to the automated test suite, the
experimental benchmarking framework performs
correctness validation during benchmark execution.

Each navigation execution is checked for:

- Correct initial position.
- Valid executed movements.
- Absence of obstacle collisions.
- Correct final position for successful navigation.
- Consistency between trajectory length and path cost.
- Navigation cost not below the BFS optimal reference.
- Successful navigation for BFS-reachable configurations.

Deterministic performance metrics are also checked
for consistency across repeated executions of
the same experimental configuration.

These validations provide an additional layer
of correctness assurance during the full
experimental evaluation.

### 11. Smoke Testing

Reduced benchmark configurations are provided
for rapid functional validation of the
experimental framework.

| Smoke-Test Experiment | Configurations | Executions |
|---|---:|---:|
| Scalability | 2 | 6 |
| Sensing radius | 3 | 9 |
| External benchmark | 2 | 18 |
| **Total** | **7** | **33** |

Smoke tests validate the interaction between
algorithm implementations, benchmark execution,
metrics collection, result aggregation, and
experimental output generation.

#### Execute Scalability Smoke Test

```bash
python main.py --experiment scalability --smoke-test
```

#### Execute Sensing Radius Smoke Test

```bash
python main.py --experiment sensing --smoke-test
```

#### Execute External Benchmark Smoke Test

```bash
python main.py --experiment external-random --smoke-test
```

Smoke-test outputs are stored separately from
full experimental results.

### 12. Command-Line Interface Validation

All nine command-line operations were exercised
during development and final functional validation.

| Operation | Validation Status |
|---|---|
| Environment demonstration | Passed |
| Navigation comparison | Passed |
| Scalability smoke benchmark | Passed |
| Sensing radius smoke benchmark | Passed |
| External benchmark smoke test | Passed |
| Results analysis | Passed |
| Static visualization generation | Passed |
| Navigation animation generation | Passed |
| Automated correctness testing | Passed |

This validation ensures that the centralized
command-line interface provides access to the
major functional components of the framework.

### 13. Running the Automated Test Suite

Execute the complete automated test suite using:

```bash
python main.py --experiment test
```

Alternatively, execute Pytest directly:

```bash
python -m pytest tests/ -v
```

For a concise test summary:

```bash
python -m pytest tests/ -q
```

To execute the Adaptive A* test suite independently:

```bash
python -m pytest tests/test_adaptive_astar.py -v
```

### 14. Test Execution Results

The final automated test execution in the
development environment produced:

```text
164 passed in 1.64s
```

Test execution time may vary depending on
hardware configuration, operating system,
Python version, and system workload.

### 15. Overall Validation Summary

| Validation Category | Result |
|---|---:|
| Automated correctness tests passed | 164/164 |
| Automated test pass rate | 100% |
| Final smoke-test executions | 33 |
| Command-line operations validated | 9/9 |
| Full benchmark configurations | 240 |
| Full benchmark executions | 2,160 |
| Reachable benchmark configurations | 204 |
| Reachable-goal navigation success | 100% |
| Static research visualizations generated | 24 |
| Navigation animations generated | 3 |

The combination of deterministic testing,
randomized testing, integration testing,
independent BFS reference validation, and
benchmark-level validation provides multiple
layers of correctness assurance.

### 16. Testing Scope and Limitations

The automated test suite validates the implemented
algorithms and simulation framework under the
environmental assumptions defined in this study.

Passing all automated tests does not constitute
a formal mathematical proof of implementation
correctness or guarantee correct behavior under
every possible environmental configuration.

The current validation does not establish
correctness under:

- Dynamic moving obstacles.
- Noisy or uncertain sensor measurements.
- Nonuniform or decreasing transition costs.
- Continuous-state navigation.
- Physical robotic hardware constraints.
- Real-world localization uncertainty.
- Multi-robot coordination.

Formal code coverage measurements and
cross-platform compatibility testing are
outside the current evaluation scope.

Additional validation would be required before
deploying the framework in physical robotic
systems or safety-critical applications.

---

## Reproducibility

Reproducibility is a fundamental objective of this
research project.

The framework is designed to enable researchers and
developers to reproduce the experimental configurations,
execute the planning algorithms, validate navigation
correctness, regenerate comparative analysis, and
recreate research visualizations.

### 1. Reproducibility Principles

The project incorporates the following mechanisms
to support reproducible research:

- Version-pinned Python dependencies.
- Deterministic synthetic environment generation.
- Fixed experimental configurations.
- Standardized external benchmark datasets.
- Consistent movement and sensing assumptions.
- Independent algorithm and robot instances.
- Controlled algorithm execution order.
- Repeated runtime measurements.
- Automated correctness validation.
- Independent BFS optimal path references.
- Structured experimental CSV outputs.
- Reusable analysis and visualization scripts.
- Centralized command-line execution.

### 2. Software Environment

The project was developed using Python 3.14
with the following third-party dependencies.

| Dependency | Version |
|---|---|
| NumPy | 2.5.5 |
| Pandas | 3.1.2 |
| Matplotlib | 3.11.2 |
| Pillow | 13.0.0 |
| Pytest | 9.2.0 |

All project-specific third-party dependencies are
specified in:

[requirements.txt](requirements.txt)

A dedicated virtual environment is recommended
when reproducing the experiments.

```bash
python3.14 -m venv .venv

source .venv/bin/activate

python -m pip install --upgrade pip

python -m pip install -r requirements.txt

python -m pip check
```

The original development and experimental
environment uses macOS.

Compatibility with other operating systems
requires independent validation.

### 3. Deterministic Environment Generation

Synthetic environments are generated using
predefined random seeds.

```text
42, 43, 44, 45, 46
```

For a given grid dimension, obstacle density,
and random seed, the environment generator
is designed to reproduce the same underlying
obstacle configuration.

Each synthetic environment is identified by
its experimental parameters.

Example:

```text
random_100x100_density_30_seed_42
```

This identifier represents:

| Parameter | Value |
|---|---|
| Grid dimensions | 100×100 |
| Obstacle density | 30% |
| Random seed | 42 |

Deterministic environment generation enables
matched comparisons across algorithms and
sensing radii.

### 4. External Dataset Reproducibility

The external benchmark uses publicly available
grid-based pathfinding datasets from the
Moving AI Lab.

Dataset source:

[Moving AI Lab - Grid-Based Pathfinding Benchmarks](https://www.movingai.com/benchmarks/grids.html)

The evaluated dataset consists of nine Random512
maps:

```text
random512-10-0
random512-10-1
random512-10-2

random512-20-0
random512-20-1
random512-20-2

random512-30-0
random512-30-1
random512-30-2
```

For each map, the first scenario belonging
to each of the following selected buckets
is evaluated:

```text
10, 25, 50, 75, 100
```

This produces 45 external navigation problems.

#### Expected Dataset Directory Structure

```text
datasets/
└── maps/
    └── random/
        ├── random-map/
        │   ├── random512-10-0.map
        │   ├── random512-10-1.map
        │   └── ...
        │
        └── random-scen/
            ├── random512-10-0.map.scen
            ├── random512-10-1.map.scen
            └── ...
```

The original map and scenario files must be
available in the expected directory structure
before executing the external benchmark.

The original Moving AI dataset attribution
and applicable distribution terms must be
preserved.

### 5. Fixed Experimental Configurations

All full benchmark configurations are defined
through the centralized experiment entry point.

| Parameter | Scalability | Sensing Radius | External Benchmark |
|---|---|---|---|
| Grid dimensions | 10, 25, 50, 100 | 25, 50, 100 | 512 |
| Obstacle densities | 10%, 20%, 30% | 10%, 20%, 30% | 10%, 20%, 30% |
| Random seeds | 42–46 | 42–46 | Dataset-defined |
| Map identifiers | Generated | Generated | 0, 1, 2 |
| Scenario buckets | N/A | N/A | 10, 25, 50, 75, 100 |
| Sensing radii | 1 | 1, 2, 3 | 1 |
| Algorithms | 3 | 3 | 3 |
| Repetitions | 3 | 3 | 3 |
| Configurations | 60 | 135 | 45 |
| Executions | 540 | 1,215 | 405 |
| Aggregated records | 180 | 405 | 135 |

All grid dimensions represent square environments.

The complete experimental evaluation consists
of 240 benchmark configurations and 2,160
configured algorithm executions.

### 6. Algorithm Initialization and Isolation

Each experimental execution initializes
independent instances of the:

- Grid environment.
- Autonomous robot.
- Navigation simulator.
- Selected planning algorithm.

This prevents search information from being
shared between independent executions.

Repeated A* starts each planning operation
with fresh search-specific data structures.

D* Lite retains incremental search information
only within the current navigation execution.

Adaptive A* retains learned heuristic values
only within the current navigation execution.

All retained algorithm information is discarded
when a new independent execution begins.

### 7. Consistent Search and Navigation Behavior

The framework maintains consistent experimental
behavior through:

- Fixed neighboring-state traversal order.
- Deterministic priority queue tie-breaking.
- Consistent movement constraints.
- Uniform transition costs.
- Identical sensing mechanisms.
- Identical initial environmental knowledge.
- Consistent replanning conditions.
- Fixed goal positions.
- Consistent execution safety limits.

The maximum navigation step limit is defined
using the number of cells in the environment.

$$
N_{cells} = H \times W
$$

$$
N_{max\ steps} = N_{cells}^{2}
$$

Where $H$ and $W$ represent the environment
height and width.

The execution limit provides a safeguard
against unintended nonterminating navigation.

### 8. Algorithm Execution Order

Each full benchmark configuration is evaluated
three times per algorithm.

The execution order is rotated across repetitions
to reduce systematic execution-order bias.

| Repetition | First | Second | Third |
|---|---|---|---|
| 1 | Repeated A* | D* Lite | Adaptive A* |
| 2 | D* Lite | Adaptive A* | Repeated A* |
| 3 | Adaptive A* | Repeated A* | D* Lite |

This ensures that each algorithm occupies
each execution position once within a full
benchmark configuration.

Execution-order rotation reduces potential
systematic timing bias but does not eliminate
all hardware, operating system, or background
workload effects.

### 9. Runtime Measurement Reproducibility

Runtime measurements are inherently influenced
by the computational environment.

Potential sources of variation include:

- Processor architecture and performance.
- Available system memory.
- Operating system.
- Python interpreter version.
- Dependency versions.
- Background processes.
- CPU scheduling.
- Thermal conditions.
- System workload.

To reduce the influence of occasional runtime
fluctuations, each full benchmark configuration
is executed three times per algorithm.

The representative planning runtime is
computed using the median:

$$
T_{representative} =
\operatorname{median}(T_1,T_2,T_3)
$$

Minimum and maximum planning runtimes are
also retained.

The same median aggregation approach is used
for total simulation runtime.

The runtime repetitions improve measurement
stability but do not constitute independent
environment samples or formal statistical
significance testing.

### 10. Deterministic Metric Validation

The benchmarking framework checks deterministic
navigation and computational metrics for
consistency across repeated executions.

These include metrics such as:

- Navigation success.
- Navigation path cost.
- Planning calls.
- Replanning count.
- State expansions.
- Priority queue insertions.
- Discovered obstacles.

For identical experimental configurations
and algorithm implementations, deterministic
metrics are expected to remain consistent
across repeated executions.

Runtime measurements are not expected to
be identical.

Changes to algorithm implementations,
neighbor ordering, priority queue tie-breaking,
or environment generation may affect
deterministic results.

### 11. Independent Optimal Path Reference

The offline BFS reference is recomputed for
each benchmark problem using complete
environmental knowledge and the project's
four-connected movement model.

This provides an independent reference for:

- Goal reachability.
- Optimal path cost.
- Navigation trajectory validation.
- Path suboptimality.
- Navigation path overhead.

The original Moving AI octile reference
costs are not used directly because they
correspond to different movement constraints.

### 12. Experimental Output Reproducibility

The framework stores experimental results
in structured CSV files.

Primary benchmark result files:

```text
results/metrics/scalability_results.csv

results/metrics/sensing_results.csv

results/metrics/external_random_results.csv
```

Each aggregated result record represents
an algorithm evaluated under a specific
benchmark configuration.

The full experimental evaluation produces:

| Experiment | Aggregated Records |
|---|---:|
| Scalability | 180 |
| Sensing radius | 405 |
| External benchmark | 135 |
| **Total** | **720** |

Additional derived CSV files contain
comparative statistics, reliability analysis,
and experimental summaries.

The structured output format enables
independent analysis using Python, Pandas,
R, spreadsheet applications, or other
statistical analysis tools.

### 13. Complete Research Reproduction

The following workflow reproduces the complete
experimental evaluation.

#### Step 1: Validate the Installation

```bash
python main.py --experiment test
```

Expected result:

```text
164 passed
```

#### Step 2: Execute Reduced Smoke Benchmarks

```bash
python main.py --experiment scalability --smoke-test

python main.py --experiment sensing --smoke-test

python main.py --experiment external-random --smoke-test
```

These commands provide rapid functional
validation before executing the complete
benchmark suite.

#### Step 3: Execute Full Benchmark Experiments

```bash
python main.py --experiment scalability

python main.py --experiment sensing

python main.py --experiment external-random
```

#### Step 4: Regenerate Comparative Analysis

```bash
python main.py --experiment analysis
```

#### Step 5: Regenerate Static Research Visualizations

```bash
python main.py --experiment visualize
```

#### Step 6: Regenerate Navigation Animations

```bash
python main.py --experiment animation
```

### 14. Analysis-Only Reproduction

Researchers interested in examining the
reported findings without repeating all
2,160 experimental executions can use
the existing benchmark result CSV files.

```bash
python main.py --experiment analysis

python main.py --experiment visualize
```

Navigation animations can be regenerated
independently:

```bash
python main.py --experiment animation
```

This workflow supports independent inspection
and visualization of the experimental findings
without requiring full benchmark execution.

### 15. Preservation of Original Experimental Results

Full benchmark execution may overwrite
existing experimental result files.

Researchers are encouraged to preserve
the original result files before conducting
new experimental executions.

The original results should be retained
separately when:

- Evaluating alternative hardware.
- Modifying algorithm implementations.
- Changing experimental configurations.
- Introducing additional algorithms.
- Comparing different Python versions.
- Evaluating alternative sensing models.

Smoke-test outputs use separate filename
prefixes and visualization directories to
avoid overwriting full benchmark results.

### 16. Recommended Experimental Environment Metadata

When independently reproducing the research,
the following environment information should
be recorded:

| Metadata | Purpose |
|---|---|
| Operating system and version | Platform identification |
| Processor model | Runtime comparison |
| Processor architecture | Computational environment |
| Available system memory | Resource characterization |
| Python version | Interpreter reproducibility |
| Dependency versions | Software environment |
| Git commit identifier | Source code version |
| Dataset version or checksum | Dataset integrity |
| Experiment execution date | Experimental provenance |
| Benchmark configuration | Experimental consistency |

The following commands can be used to capture
basic software environment information.

```bash
python --version

python -m pip freeze

python -m pip check

git rev-parse HEAD
```

Recording this information improves experimental
traceability and supports meaningful comparisons
between independent research executions.

### 17. Reproducibility Checklist

Before reproducing the full experimental evaluation:

- [ ] Obtain the project source code.
- [ ] Record the source code version.
- [ ] Install the required Python version.
- [ ] Create an isolated virtual environment.
- [ ] Install version-pinned dependencies.
- [ ] Validate dependency installation.
- [ ] Obtain the required Moving AI benchmark datasets.
- [ ] Verify dataset directory structure.
- [ ] Execute all automated correctness tests.
- [ ] Execute the three smoke benchmarks.
- [ ] Record computational environment information.
- [ ] Preserve the original experimental results.
- [ ] Execute the full scalability benchmark.
- [ ] Execute the full sensing radius benchmark.
- [ ] Execute the full external benchmark.
- [ ] Regenerate comparative analysis.
- [ ] Regenerate all static research visualizations.
- [ ] Regenerate navigation animations.
- [ ] Compare deterministic metrics against original results.
- [ ] Evaluate runtime differences in the context of hardware.
- [ ] Document any deviations from the original methodology.

### 18. Reproducibility Scope and Limitations

The project is designed to support reproducibility
of experimental configurations, deterministic
algorithm behavior, navigation results, statistical
analysis, and research visualizations.

However, identical computational runtime
measurements cannot be guaranteed across
different execution environments.

Version-pinned direct dependencies improve
software environment consistency but do not
constitute a complete dependency lockfile.

Independent reproduction on additional operating
systems and hardware configurations remains
outside the current experimental evaluation.

Dataset checksums, complete computational
environment metadata, and source code release
identifiers should accompany the finalized
research release.

The reproducibility mechanisms provided by
this framework establish a foundation for
independent validation, comparative research,
and future extensions of autonomous navigation
algorithms.

---

## Research Limitations

Although the experimental results demonstrate the
effectiveness of incremental search and environmental
perception in autonomous navigation, several limitations
must be considered when interpreting the findings.

These limitations define the scope of the current
research and identify opportunities for future
investigation.

### 1. Static Ground Truth Environments

The current simulation assumes that obstacles remain
stationary throughout autonomous navigation.

The ground truth environment does not change during
an individual navigation execution.

Changes to the robot's planning map occur only when
previously unknown environmental information is
discovered through local sensing.

Consequently, the current experiments evaluate
navigation under incomplete environmental knowledge
rather than navigation in physically dynamic
environments.

The framework does not currently evaluate:

- Moving obstacles.
- Temporarily blocked navigation routes.
- Newly introduced obstacles.
- Removal of existing obstacles during navigation.
- Time-dependent environmental changes.
- Dynamic interactions with other autonomous agents.

Although D* Lite supports incremental repair following
changes in edge costs, its behavior under physically
dynamic conditions is outside the current experimental
evaluation.

### 2. Optimistic Treatment of Unknown Cells

The robot initially assumes that unknown environmental
cells are traversable.

This optimistic planning strategy allows the robot
to construct navigation paths through unexplored
regions.

When previously unknown obstacles are discovered,
the corresponding cells become blocked in the
planning map.

The current study does not evaluate alternative
strategies such as:

- Treating unknown cells as blocked.
- Assigning additional traversal costs to unknown cells.
- Probabilistic occupancy estimation.
- Risk-aware navigation.
- Information-gain-based exploration.
- Frontier-based exploration.

Treating unknown cells as blocked would require
an additional exploration mechanism to identify
and navigate toward accessible unexplored regions.

The selected optimistic planning assumption may
influence replanning frequency, navigation path
overhead, and comparative algorithm performance.

### 3. Idealized Local Sensing

The simulation uses a deterministic Manhattan-distance
sensing model with perfect environmental observations.

Every cell within the configured sensing radius
is assumed to be observed accurately.

The sensing model does not incorporate:

- Sensor noise.
- Measurement uncertainty.
- False obstacle detections.
- Missed obstacle detections.
- Sensor occlusion.
- Restricted fields of view.
- Sensor latency.
- Localization errors.
- Environmental interference.

Furthermore, the sensing mechanism can observe
cells within its configured radius without modeling
physical line-of-sight restrictions.

Physical robotic systems commonly use sensors such
as LiDAR, cameras, ultrasonic sensors, and depth
sensors, each of which introduces additional
operational constraints.

Therefore, the observed improvements associated
with increased sensing radius should not be
interpreted as direct predictions of physical
sensor performance.

### 4. Discrete Two-Dimensional Environment

The current framework represents the environment
as a two-dimensional occupancy grid.

The robot's state is represented using discrete
row and column coordinates.

$$
s = (r,c)
$$

The simulation does not incorporate:

- Continuous spatial coordinates.
- Three-dimensional environments.
- Robot orientation.
- Robot velocity.
- Acceleration and deceleration.
- Angular movement.
- Physical robot dimensions.
- Turning radius constraints.
- Kinematic constraints.
- Dynamic motion constraints.

Consequently, the current research focuses on
discrete path planning rather than complete
robotic motion planning and control.

### 5. Four-Connected Movement Model

The robot is restricted to four-connected
movement.

$$
N(r,c) =
\{(r-1,c),(r+1,c),(r,c-1),(r,c+1)\}
$$

Diagonal movement is not permitted.

This simplifies the movement model and enables
the use of Manhattan distance as a consistent
initial heuristic.

However, it limits the range of navigation
trajectories available to the robot.

The current experiments do not evaluate:

- Eight-connected grid navigation.
- Any-angle path planning.
- Continuous trajectory generation.
- Orientation-dependent movement.
- Path smoothing.
- Curvature-constrained navigation.

Alternative movement models may produce different
navigation costs, search behavior, and comparative
algorithm performance.

### 6. Uniform Transition Costs

All valid movements have a uniform unit cost.

$$
c(s,s') = 1
$$

Invalid or blocked transitions are assigned
infinite cost.

$$
c(s,s') = \infty
$$

This binary transition model does not represent
environments where different regions have
different traversal costs.

The current evaluation does not incorporate:

- Terrain-dependent traversal costs.
- Energy consumption.
- Battery constraints.
- Surface conditions.
- Traversal risk.
- Traffic congestion.
- Time-dependent movement costs.
- Multi-objective optimization.

The observed computational advantages may differ
when algorithms operate on weighted graphs or
environments with heterogeneous traversal costs.

### 7. Fixed Goal and Nondecreasing Planning Costs

The goal position remains fixed throughout each
navigation execution.

The robot's planning map initially considers
unknown cells traversable.

As obstacles are discovered, corresponding
transition costs increase from finite values
to infinity.

The current benchmark methodology therefore
primarily evaluates nondecreasing planning costs.

This assumption is particularly relevant to
the Adaptive A* implementation, which retains
learned heuristic values across successive
planning operations.

Previously learned heuristic estimates may
require invalidation or modification when
transition costs decrease.

The current experiments do not evaluate:

- Moving goal positions.
- Multiple sequential navigation goals.
- Decreasing transition costs during navigation.
- Persistent heuristic learning across independent
  navigation problems.

Although the Adaptive A* implementation supports
resetting its heuristic cache when the goal
changes, changing goals during autonomous
navigation is outside the current benchmark scope.

### 8. Replanning Policy

All three algorithms use a common replanning
policy.

A new planning operation is triggered when:

- No current planned path exists.
- Newly discovered obstacles invalidate the
  remaining planned path.

The robot does not necessarily replan immediately
after every environmental observation.

For D* Lite, discovered planning-map changes
that do not invalidate the current path can
be accumulated and processed during a subsequent
planning operation.

This policy supports consistent comparisons
across the three algorithms.

However, alternative replanning strategies
may produce different results.

Examples include:

- Replanning after every environmental change.
- Replanning after every movement.
- Periodic replanning.
- Proactive replanning.
- Risk-triggered replanning.
- Time-constrained replanning.
- Event-driven incremental updates.

The reported performance therefore reflects
both the planning algorithms and the selected
navigation and replanning policy.

### 9. Limited Algorithm Selection

The current research evaluates three classical
heuristic search strategies:

- Repeated A*
- D* Lite
- Adaptive A*

These algorithms represent three different
approaches to search information management:

| Algorithm | Search Strategy |
|---|---|
| Repeated A* | Fresh heuristic search |
| D* Lite | Incremental search repair |
| Adaptive A* | Adaptive heuristic learning |

The study does not provide a comprehensive
comparison of all available path planning
algorithms.

Additional algorithms outside the current
evaluation include:

- Lifelong Planning A* (LPA*).
- Anytime Repairing A* (ARA*).
- Anytime Dynamic A* (AD*).
- Weighted A*.
- Theta*.
- Field D*.
- Rapidly-exploring Random Trees (RRT).
- RRT*.
- Probabilistic Roadmaps (PRM).
- Learning-based navigation algorithms.

The research conclusions are therefore limited
to the evaluated algorithms and their specific
implementations.

### 10. Limited Environmental Diversity

The synthetic experiments use randomly generated
grid environments with obstacle densities of
10%, 20%, and 30%.

The external benchmark uses the Random512
dataset from the Moving AI Lab.

Although these environments provide controlled
conditions for comparative evaluation, they do
not represent the full diversity of real-world
navigation environments.

Additional environment categories not evaluated
include:

- Structured maze environments.
- Indoor building layouts.
- Warehouse environments.
- Office floor plans.
- Urban road networks.
- Unstructured outdoor terrain.
- Game-based navigation maps.
- Narrow passage environments.
- Highly cluttered environments.
- Three-dimensional environments.

Different environmental structures may affect
heuristic accuracy, search complexity, obstacle
discovery, and the effectiveness of incremental
search.

### 11. Limited Random Seeds and Scenario Sampling

The synthetic benchmarks use five predefined
random seeds.

```text
42, 43, 44, 45, 46
```

The external benchmark evaluates nine Random512
maps and five selected scenario buckets per map.

Only one scenario from each selected bucket
is evaluated for each map.

Although the complete experimental evaluation
contains 240 configurations and 2,160 configured
executions, these executions do not represent
2,160 independent environments.

The experimental configurations include repeated
algorithm evaluations, repeated runtime
measurements, and reuse of underlying environments
across sensing radii.

The selected samples provide a controlled
comparative evaluation but may not capture
the complete distribution of possible
navigation workloads.

Larger sample sizes, additional random seeds,
and broader scenario sampling would improve
the generalizability of the findings.

### 12. Limited Runtime Repetitions

Each full benchmark configuration is executed
three times per algorithm.

Median runtime aggregation is used to reduce
the influence of occasional timing fluctuations.

However, three repetitions provide limited
information about runtime variability.

The current evaluation does not establish:

- Comprehensive runtime distributions.
- Confidence intervals for runtime estimates.
- Statistical power.
- Sensitivity to different system workloads.
- Performance stability across hardware platforms.

Additional repetitions and controlled computational
conditions would improve the reliability of
runtime comparisons.

### 13. Absence of Formal Statistical Significance Testing

The experimental analysis uses descriptive
statistical measures, including:

- Arithmetic means.
- Median runtimes.
- Aggregate expansion reductions.
- Mean paired expansion reductions.
- Aggregate planning speedups.
- Median paired planning speedups.
- Comparative win counts.

The current research does not perform formal
statistical significance testing.

Specifically, the evaluation does not include:

- Hypothesis significance tests.
- Confidence intervals.
- Bootstrap uncertainty estimation.
- Formal effect size analysis.
- Multiple comparison corrections.
- Statistical power analysis.

Consequently, the reported findings should
be interpreted as observed empirical differences
within the evaluated configurations.

The research does not establish that every
observed performance difference is statistically
significant or generalizable to a broader
population of navigation environments.

### 14. Hardware and Implementation Dependency

Computational runtime is influenced by the
software and hardware environment.

The algorithms are implemented in Python,
using implementation-specific data structures
and computational operations.

Performance may be influenced by:

- Python interpreter overhead.
- Priority queue implementation.
- Dictionary and set operations.
- Memory allocation.
- Algorithm-specific bookkeeping.
- State representation.
- Neighbor traversal order.
- Priority queue tie-breaking.
- Processor architecture.
- Available memory.
- Operating system scheduling.
- Background computational workload.

The measured planning speedups represent
the performance of the implemented algorithms
within the evaluated computational environment.

They should not be interpreted as universal
runtime guarantees for alternative implementations
or programming languages.

### 15. State Expansion Measurement Differences

State expansions provide an important measure
of computational search effort.

However, a state expansion does not necessarily
represent an equivalent computational operation
across all three algorithms.

Repeated A* and Adaptive A* perform forward
heuristic search using conventional search
structures.

D* Lite performs incremental backward search
while maintaining cost-to-go estimates, one-step
lookahead values, and priority queue consistency.

Consequently, the computational cost associated
with processing an individual state can differ
between algorithms.

This explains why a reduction in state expansions
does not necessarily produce an equivalent
reduction in planning runtime.

Both metrics must be considered when evaluating
computational efficiency.

### 16. Limited Computational Resource Metrics

The current evaluation primarily measures
computational search effort and execution time.

The framework does not systematically measure:

- Peak memory consumption.
- Average memory consumption.
- CPU utilization.
- Energy consumption.
- Priority queue memory footprint.
- Heuristic cache memory footprint.
- Processor-level performance counters.
- Garbage collection overhead.

Incremental search and adaptive heuristic
learning retain information across planning
operations.

This persistent information may introduce
additional memory requirements compared with
fresh heuristic search.

A comprehensive computational evaluation would
therefore benefit from explicit memory and
resource utilization measurements.

### 17. Offline BFS Reference Assumptions

Breadth-First Search is used as an offline
optimal path reference under complete
environmental knowledge.

The BFS reference has access to information
that is not initially available to the
autonomous navigation algorithms.

Consequently, navigation path overhead measures
the difference between the executed trajectory
and a full-knowledge optimal path.

It does not necessarily measure avoidable
algorithmic inefficiency.

Some additional navigation movements may be
unavoidable when the robot has incomplete
environmental information.

The current research does not compute an
optimal navigation policy under partial
observability or compare against a theoretical
optimal online exploration strategy.

### 18. Single-Agent Navigation

The framework evaluates a single autonomous
robot navigating toward a designated goal.

The current research does not incorporate:

- Multi-robot coordination.
- Inter-agent communication.
- Collaborative environmental mapping.
- Shared planning information.
- Collision avoidance between robots.
- Distributed task allocation.
- Cooperative exploration.
- Adversarial agents.

Multi-agent navigation introduces additional
coordination, communication, and decision-making
requirements that are outside the current
research scope.

### 19. Simulation-Only Evaluation

All experimental evaluations are conducted
within a custom Python-based grid simulation.

The algorithms have not been integrated with
physical robotic platforms or high-fidelity
robotics simulation environments.

The current research does not include:

- ROS 2 integration.
- Gazebo simulation.
- Physical mobile robot deployment.
- Simultaneous Localization and Mapping (SLAM).
- Sensor fusion.
- Real-time motion control.
- Hardware-in-the-loop testing.
- Real-world safety validation.

Consequently, the findings establish empirical
performance within the implemented simulation
framework rather than physical robotic
deployment readiness.

### 20. Animation and Visualization Limitations

The generated navigation animations provide
qualitative illustrations of autonomous
navigation behavior.

The animation frame duration is configured
for visual interpretation rather than
representing actual algorithm execution time.

The animation replay mechanism has not been
exhaustively validated for every possible
trajectory, particularly trajectories involving
repeated visits to the same state.

The animations should therefore be interpreted
as illustrative demonstrations rather than
independent correctness or runtime measurements.

Quantitative research conclusions are derived
from the recorded experimental metrics rather
than animation playback.

### 21. Research Contribution and Novelty

The project implements and evaluates established
heuristic search algorithms.

Repeated A*, D* Lite, and Adaptive A* are based
on existing search methodologies described
in the research literature.

The project does not propose a fundamentally
new path planning algorithm.

Its contribution consists of:

- A unified autonomous navigation framework.
- Consistent implementations of three search
  information management strategies.
- Controlled comparative experimentation.
- Evaluation of computational scalability.
- Analysis of sensing radius effects.
- Integration with established external benchmarks.
- Independent BFS-based correctness validation.
- Reproducible experimental workflows.
- Quantitative and qualitative research analysis.

The research contribution is therefore primarily
experimental, comparative, and implementation-oriented.

### 22. Limitations Summary

| Category | Current Limitation | Potential Extension |
|---|---|---|
| Environment | Static obstacles | Dynamic environments |
| Unknown cells | Optimistic traversal assumption | Conservative and risk-aware planning |
| Perception | Perfect local sensing | Noisy and probabilistic sensing |
| State space | Discrete 2D grid | Continuous and 3D environments |
| Movement | Four-connected | Any-angle and continuous motion |
| Transition costs | Uniform unit cost | Weighted and dynamic costs |
| Goal | Fixed | Dynamic and multiple goals |
| Replanning | Path invalidation-based | Adaptive replanning strategies |
| Algorithms | Three classical planners | Additional search and learning-based planners |
| Datasets | Random grid environments | Structured and real-world maps |
| Sampling | Limited seeds and scenarios | Broader experimental sampling |
| Runtime | Three repetitions | Larger repeated evaluations |
| Statistics | Descriptive analysis | Formal statistical inference |
| Resources | Search effort and runtime | Memory, CPU, and energy profiling |
| Optimal reference | Full-knowledge BFS | Partial-observability reference policies |
| Agents | Single robot | Multi-agent coordination |
| Deployment | Python simulation | ROS 2, Gazebo, and physical robots |
| Visualization | Illustrative replay | Exhaustive trajectory replay validation |
| Contribution | Comparative evaluation | Novel algorithm development |

These limitations establish the boundaries of
the current research findings and provide a
structured foundation for future investigation.

The experimental results demonstrate the
potential benefits of reusable search computation
and effective environmental perception within
the evaluated conditions.

Further research is required to establish
whether these advantages generalize to dynamic,
uncertain, continuous, multi-agent, and
physical robotic environments.

---

## Future Research Directions

The current research establishes a foundational
framework for evaluating autonomous navigation
algorithms in partially unknown environments.

The modular architecture provides opportunities
to extend the research toward more sophisticated
planning algorithms, realistic environmental
perception, intelligent autonomous agents,
reinforcement learning, and physical robotic systems.

### 1. Conservative and Risk-Aware Navigation

The current implementation assumes that unknown
environmental cells are initially traversable.

A proposed research extension is to evaluate
alternative strategies for handling incomplete
environmental knowledge.

Potential strategies include:

- Optimistic planning: unknown cells are traversable.
- Conservative planning: unknown cells are blocked.
- Risk-aware planning: unknown cells have additional
  traversal costs.
- Probabilistic planning: traversal decisions depend
  on estimated occupancy probabilities.

A generalized traversal cost model could be
defined as:

$$
c(s,s') =
\begin{cases}
1, & \text{known free cell} \\
1+\lambda, & \text{unknown cell} \\
\infty, & \text{known blocked cell}
\end{cases}
$$

Where $\lambda \geq 0$ represents an additional
penalty associated with traversing unknown regions.

Conservative planning would require an additional
exploration mechanism, such as frontier-based
exploration, to discover feasible routes through
previously unexplored environments.

#### Research Question

How does the treatment of unknown environmental
regions influence navigation safety, exploration
efficiency, replanning frequency, and computational
performance?

This direction extends the conservative planning
approach suggested by the course instructor.

### 2. Dynamic Environments and Moving Obstacles

The current experiments evaluate static ground
truth environments with dynamically acquired
environmental knowledge.

Future research could introduce physically
changing environments.

Potential extensions include:

- Moving obstacles.
- Randomly appearing obstacles.
- Removal of existing obstacles.
- Temporarily blocked navigation routes.
- Predictable obstacle movement patterns.
- Unpredictable environmental changes.
- Time-dependent traversal costs.
- Moving autonomous agents.

A time-dependent environment could be represented as:

$$
\mathcal{E}_t = (S,C_t)
$$

Where:

- $S$ represents the environmental state space.
- $C_t$ represents the transition cost function
  at time $t$.

Transition costs would be allowed to increase
or decrease as environmental conditions change.

The Adaptive A* implementation would require
appropriate heuristic invalidation or adaptation
when transition costs decrease.

#### Research Question

How effectively can incremental search algorithms
repair navigation solutions when environmental
changes occur independently of the robot's
exploration process?

This direction extends the dynamic obstacle
evaluation suggested by the course instructor.

### 3. Additional Heuristic Search Algorithms

The current framework evaluates three distinct
approaches to heuristic search.

Future research could extend the comparative
evaluation to additional planning algorithms.

| Algorithm | Research Focus |
|---|---|
| Lifelong Planning A* (LPA*) | Incremental heuristic search |
| Anytime Repairing A* (ARA*) | Anytime planning and bounded suboptimality |
| Anytime Dynamic A* (AD*) | Anytime and incremental planning |
| Weighted A* | Speed-quality trade-offs |
| Theta* | Any-angle path planning |
| Field D* | Interpolated path planning |
| Dijkstra's Algorithm | Uninformed optimal search baseline |
| Rapidly-exploring Random Trees (RRT) | Sampling-based motion planning |
| RRT* | Asymptotically optimal sampling-based planning |
| Probabilistic Roadmaps (PRM) | Roadmap-based motion planning |

Additional algorithms would require appropriate
adaptations to ensure fair comparisons under
compatible environmental and movement models.

### 4. Anytime Planning with ARA*

Anytime Repairing A* represents a particularly
relevant extension to the current research.

ARA* initially uses an inflated heuristic to
obtain a potentially suboptimal solution quickly.

$$
f(s) = g(s) + \epsilon h(s)
$$

Where:

- $g(s)$ represents the accumulated path cost.
- $h(s)$ represents the heuristic estimate.
- $\epsilon \geq 1$ represents the heuristic
  inflation factor.

The inflation factor is progressively reduced
as additional computational resources become
available.

$$
\epsilon_0 > \epsilon_1 > \cdots > 1
$$

Under the algorithm's required assumptions,
ARA* provides bounded-suboptimal solutions
and progressively improves solution quality.

Potential evaluation metrics include:

- Time to first feasible solution.
- Initial solution quality.
- Solution improvement over time.
- Suboptimality bounds.
- Computational effort.
- Performance under planning deadlines.
- Navigation quality under time constraints.

#### Research Question

Can anytime planning provide more effective
navigation decisions when autonomous agents
operate under strict computational deadlines?

ARA* represents an additional research direction
suggested by the course instructor.

### 5. Adaptive Replanning Strategies

The current framework triggers replanning when
the remaining planned path becomes invalid.

Future research could investigate alternative
replanning strategies.

Potential approaches include:

- Replanning after every environmental change.
- Replanning after every movement.
- Periodic replanning.
- Event-driven replanning.
- Proactive replanning.
- Risk-triggered replanning.
- Computational budget-aware replanning.
- Learning-based replanning decisions.

An adaptive replanning policy could consider:

$$
a_t = \pi(s_t,K_t,P_t,B_t)
$$

Where:

- $s_t$ represents the robot's current state.
- $K_t$ represents current environmental knowledge.
- $P_t$ represents the current planned path.
- $B_t$ represents the available computational budget.
- $a_t$ represents the replanning decision.

#### Research Question

Can an adaptive replanning policy reduce
unnecessary computational effort while
maintaining reliable navigation performance?

### 6. Expanded Benchmark Datasets

The current external evaluation uses the
Random512 dataset from the Moving AI Lab.

Future research could evaluate a broader
range of standardized navigation environments.

Potential benchmark categories include:

- Random grid maps.
- Maze environments.
- Room-based environments.
- Game-based navigation maps.
- Indoor building layouts.
- Warehouse environments.
- Urban environments.
- Outdoor terrain maps.
- Highly structured obstacle configurations.
- Large-scale occupancy grids.

Additional experiments could incorporate:

- Larger environment dimensions.
- Higher obstacle densities.
- Additional random seeds.
- Multiple scenarios per difficulty bucket.
- Different start and goal distributions.
- Narrow passages and bottlenecks.
- Different obstacle clustering patterns.

#### Research Question

How does environmental structure influence
the effectiveness of incremental search,
heuristic learning, and repeated planning?

### 7. Probabilistic Environmental Perception

The current simulation assumes perfect local
environmental observations.

Future research could incorporate uncertainty
into the robot's environmental knowledge.

Rather than representing each cell using
a deterministic occupancy state, each cell
could maintain an occupancy probability.

$$
p_t(s) =
P(s \text{ is occupied} \mid z_{1:t})
$$

Where:

- $s$ represents an environmental cell.
- $z_{1:t}$ represents sensor observations
  received through time $t$.

Potential extensions include:

- Bayesian occupancy grid mapping.
- Probabilistic obstacle detection.
- Sensor noise modeling.
- Sensor occlusion.
- False-positive obstacle observations.
- False-negative obstacle observations.
- Sensor latency.
- Localization uncertainty.
- Sensor fusion.

A probabilistic perception model could enable
risk-aware planning decisions based on
environmental uncertainty.

#### Research Question

How does uncertainty in environmental perception
affect the reliability and computational
efficiency of autonomous navigation algorithms?

### 8. Frontier-Based and Information-Driven Exploration

The current robot primarily focuses on
reaching a designated goal using its
available environmental knowledge.

Future research could introduce explicit
exploration objectives.

Potential approaches include:

- Frontier-based exploration.
- Information gain maximization.
- Active perception.
- Uncertainty reduction.
- Exploration-exploitation balancing.
- Goal-directed environmental mapping.

A conceptual exploration utility function
could be defined as:

$$
U(s) = \alpha I(s) - \beta C(s)
$$

Where:

- $I(s)$ represents the expected information
  gain from visiting state $s$.
- $C(s)$ represents the estimated navigation
  cost of reaching state $s$.
- $\alpha$ and $\beta$ represent configurable
  weighting parameters.

The robot could select exploration targets
that balance environmental information gain
against navigation cost.

#### Research Question

Can information-driven exploration improve
navigation efficiency by strategically acquiring
environmental knowledge before committing
to uncertain paths?

### 9. Learning-Based Heuristic Functions

The current search algorithms use Manhattan
distance as their initial heuristic.

$$
h(s) =
|r_s-r_g| + |c_s-c_g|
$$

Although Manhattan distance is admissible
and consistent under the current movement
model, it does not directly account for
complex obstacle structures.

Future research could investigate learned
heuristic functions.

$$
h_{\theta}(s,g,K_t)
$$

Where:

- $s$ represents the current state.
- $g$ represents the goal state.
- $K_t$ represents available environmental knowledge.
- $\theta$ represents learned model parameters.

Potential learning approaches include:

- Supervised machine learning.
- Neural network-based heuristic estimation.
- Convolutional neural networks.
- Graph neural networks.
- Deep learning-based cost-to-go prediction.
- Reinforcement learning-based value estimation.

Training data could be generated using
independent optimal path references and
historical navigation experiences.

Potential input features include:

- Robot position.
- Goal position.
- Local occupancy information.
- Environmental obstacle density.
- Distance to nearby obstacles.
- Previously explored regions.
- Historical navigation trajectories.

Learned heuristics would require additional
validation to determine whether they preserve
admissibility, consistency, or bounded
suboptimality guarantees.

#### Research Question

Can learned heuristic functions reduce search
effort beyond conventional geometric heuristics
while maintaining acceptable navigation quality
and reliability?

### 10. Reinforcement Learning for Autonomous Navigation

Reinforcement learning represents a natural
extension of the current autonomous navigation
framework.

The navigation problem could be formulated
as a sequential decision-making problem.

A fully observable Markov Decision Process
can be represented as:

$$
\mathcal{M} = (S,A,P,R,\gamma)
$$

Where:

- $S$ represents the state space.
- $A$ represents the action space.
- $P$ represents transition probabilities.
- $R$ represents the reward function.
- $\gamma$ represents the discount factor.

Because the robot operates with incomplete
environmental knowledge, a Partially Observable
Markov Decision Process (POMDP) may provide
a more appropriate formulation.

$$
\mathcal{P} =
(S,A,P,R,\Omega,Z,\gamma)
$$

Where:

- $\Omega$ represents the observation space.
- $Z$ represents the observation probability model.

The learning agent could use its observation
history or a belief representation to make
navigation decisions.

#### Example Reward Function

$$
R_t =
\begin{cases}
+r_g, & \text{goal reached} \\
-r_c, & \text{collision or invalid action} \\
-r_m, & \text{ordinary movement}
\end{cases}
$$

Where:

- $r_g$ represents the goal-reaching reward.
- $r_c$ represents the collision penalty.
- $r_m$ represents the movement penalty.

Additional reward components could account
for computational effort, exploration,
uncertainty reduction, and navigation risk.

#### Potential Reinforcement Learning Algorithms

| Algorithm | Research Focus |
|---|---|
| Q-Learning | Model-free value-based learning |
| SARSA | On-policy temporal-difference learning |
| Deep Q-Networks (DQN) | Neural value-function approximation |
| Double DQN | Reduction of value overestimation |
| Proximal Policy Optimization (PPO) | Policy optimization |
| Actor-Critic Methods | Combined policy and value learning |
| Model-Based Reinforcement Learning | Learning and exploiting environment dynamics |

Potential evaluation metrics include:

- Goal-reaching success.
- Navigation path cost.
- Cumulative reward.
- Collision rate.
- Training convergence.
- Sample efficiency.
- Generalization to unseen environments.
- Computational inference cost.

#### Research Question

Can reinforcement learning improve autonomous
navigation decisions by learning from repeated
interaction with partially observable environments?

### 11. Hybrid Classical Search and Reinforcement Learning

Rather than replacing classical search algorithms
entirely, future research could combine
heuristic search with learned decision-making.

Potential hybrid architectures include:

- Reinforcement learning for heuristic selection.
- Reinforcement learning for replanning decisions.
- Learned heuristic functions within A*.
- Learned traversal costs within D* Lite.
- Reinforcement learning for exploration strategies.
- Classical search for global navigation.
- Learned policies for local navigation.
- Classical planning as a safety fallback.

A conceptual hybrid architecture is:

```mermaid
flowchart TD
    A["Environment"]
    A --> B["Sensor Observations"]
    B --> C["Environmental Knowledge"]
    C --> D["Learning-Based Decision Module"]
    C --> E["Classical Search Planner"]
    D --> E
    E --> F["Path Validation and Safety Constraints"]
    F --> G["Navigation Action"]
    G --> A
    G --> H["Experience and Reward"]
    H --> D
```

The learning component could improve navigation
decisions while the classical search component
provides structured planning and explicit
movement constraints.

Safety and optimality guarantees would depend
on the specific hybrid architecture and the
validation mechanisms employed.

#### Research Question

Can hybrid classical search and reinforcement
learning architectures combine the reliability
of structured planning with the adaptability
of learned navigation policies?

### 12. Multi-Agent Autonomous Navigation

The current framework evaluates a single
autonomous robot.

Future research could extend the environment
to support multiple interacting autonomous
agents.

Potential research areas include:

- Cooperative navigation.
- Multi-agent pathfinding.
- Distributed environmental mapping.
- Shared environmental knowledge.
- Inter-agent collision avoidance.
- Collaborative exploration.
- Distributed task allocation.
- Decentralized planning.
- Communication-aware coordination.
- Multi-agent reinforcement learning.

A joint multi-agent state could be represented as:

$$
S_t =
(s_t^1,s_t^2,\ldots,s_t^N)
$$

Where $N$ represents the number of autonomous
agents operating within the environment.

A corresponding joint action could be represented as:

$$
A_t =
(a_t^1,a_t^2,\ldots,a_t^N)
$$

Potential evaluation metrics include:

- Individual navigation success.
- Collective task completion.
- Total navigation cost.
- Makespan.
- Inter-agent collision rate.
- Communication overhead.
- Coordination efficiency.
- Scalability with increasing agent count.

#### Research Question

Can reusable search information and shared
environmental knowledge improve navigation
efficiency across multiple autonomous agents?

### 13. Distributed Intelligent Navigation Systems

Future research could investigate distributed
architectures in which multiple autonomous
agents collaborate through shared computational
and environmental information.

Potential architectural extensions include:

- Distributed planning services.
- Shared occupancy maps.
- Event-driven environmental updates.
- Distributed heuristic caches.
- Collaborative search information reuse.
- Edge-based navigation computation.
- Cloud-assisted global planning.
- Fault-tolerant communication.
- Decentralized decision-making.

A conceptual distributed navigation architecture is:

```mermaid
flowchart TD
    A["Autonomous Agent 1"]
    B["Autonomous Agent 2"]
    C["Autonomous Agent N"]

    A <--> D["Communication Layer"]
    B <--> D
    C <--> D

    D <--> E["Shared Environmental Knowledge"]
    D <--> F["Distributed Planning Services"]
    D <--> G["Coordination and Task Allocation"]

    E <--> F
    F <--> G
```

This research direction connects autonomous
navigation with distributed systems,
intelligent agents, and collaborative robotics.

#### Research Question

How can distributed computational architectures
support scalable, reliable, and collaborative
autonomous navigation under communication
and resource constraints?

### 14. Continuous-State Navigation and Motion Planning

The current framework uses discrete grid-based
navigation with four-connected movement.

Future research could extend the robot state
representation to continuous spatial and
orientation coordinates.

$$
s_t = (x_t,y_t,\theta_t)
$$

A more comprehensive state representation
could incorporate velocity and angular velocity.

$$
s_t = (x_t,y_t,\theta_t,v_t,\omega_t)
$$

Potential extensions include:

- Eight-connected movement.
- Any-angle path planning.
- Continuous trajectory generation.
- Path smoothing.
- Robot footprint modeling.
- Kinematic constraints.
- Dynamic motion constraints.
- Velocity-aware planning.
- Trajectory optimization.
- Sampling-based motion planning.

Potential evaluation metrics include:

- Continuous trajectory length.
- Trajectory smoothness.
- Travel time.
- Turning requirements.
- Energy consumption.
- Obstacle clearance.
- Motion feasibility.

#### Research Question

How can incremental search and learned navigation
strategies be extended from discrete path planning
to physically feasible robotic motion planning?

### 15. Computational Resource Optimization

The current evaluation primarily measures
state expansions, priority queue insertions,
planning runtime, and simulation runtime.

Future research could incorporate comprehensive
computational resource profiling.

Potential metrics include:

- Peak memory consumption.
- Average memory consumption.
- CPU utilization.
- Priority queue memory footprint.
- Persistent search state memory.
- Adaptive heuristic cache size.
- Energy consumption.
- Computational latency distributions.
- Real-time deadline compliance.

Potential implementation extensions include:

- Optimized priority queue structures.
- Compact state representations.
- Efficient memory management.
- Parallel search algorithms.
- Compiled implementations using C++ or Rust.
- Hardware-aware computational optimization.
- GPU acceleration where algorithmically appropriate.

#### Research Question

What computational trade-offs exist between
persistent search information, memory consumption,
planning latency, and navigation efficiency?

### 16. Expanded Statistical Evaluation

Future research could strengthen the empirical
evaluation through broader experimental sampling
and formal statistical analysis.

Potential extensions include:

- Additional random seeds.
- Larger scenario sample sizes.
- Increased runtime repetitions.
- Confidence interval estimation.
- Bootstrap resampling.
- Paired statistical significance tests.
- Effect size analysis.
- Runtime variability analysis.
- Cross-platform performance evaluation.
- Sensitivity analysis.
- Algorithm ablation studies.

Statistical methods should account for the
paired experimental design and dependencies
introduced by repeated use of underlying
environments.

#### Research Question

How robust are the observed computational and
navigation improvements across different
environmental distributions, implementation
configurations, and computational platforms?

### 17. ROS 2 and Gazebo Integration

A major future research direction is extending
the current Python-based simulation framework
into established robotics development
environments.

Potential integration technologies include:

| Technology | Research Purpose |
|---|---|
| ROS 2 | Robotic software communication and integration |
| Gazebo | Physics-based robotics simulation |
| Nav2 | Autonomous navigation framework |
| RViz | Robotic state and sensor visualization |
| SLAM | Localization and environmental mapping |
| LiDAR | Environmental perception |
| Sensor Fusion | Combining multiple observation sources |

A conceptual robotics integration architecture is:

```mermaid
flowchart TD
    A["Physical or Simulated Environment"]
    A --> B["LiDAR / Camera / Odometry"]
    B --> C["Localization and Mapping"]
    C --> D["Occupancy Grid / Costmap"]
    D --> E["Global Navigation Planner"]
    E --> F["Local Planner and Controller"]
    F --> G["Robot Actuation"]
    G --> A
```

The existing planning algorithms could be
adapted into global navigation planning
components within a ROS 2-based robotic system.

Such integration would require additional
interfaces, costmap handling, motion control,
and safety validation.

#### Research Question

Can the computational advantages observed in
discrete grid simulations be reproduced within
physics-based robotic navigation environments?

### 18. Physical Robotic System Validation

Following integration with robotics simulation
environments, future research could evaluate
the planning algorithms using physical
mobile robots.

Potential research activities include:

- Physical robot navigation.
- Real-time obstacle detection.
- Dynamic environmental mapping.
- Sensor-based localization.
- Autonomous replanning.
- Hardware-in-the-loop evaluation.
- Indoor autonomous navigation.
- Warehouse navigation.
- Collaborative mobile robotics.

Physical validation would introduce additional
constraints involving:

- Sensor accuracy.
- Mechanical limitations.
- Communication latency.
- Battery consumption.
- Motion control.
- Environmental uncertainty.
- Real-time computational requirements.
- Operational safety.

#### Research Question

How effectively do incremental search,
adaptive heuristics, and learning-based
navigation strategies perform under real-world
physical robotic constraints?

### 19. Physical AI and Embodied Intelligence

The long-term research direction is to extend
the current framework toward Physical AI
and embodied intelligent systems.

Physical AI combines environmental perception,
reasoning, planning, learning, decision-making,
and physical action within autonomous systems.

A conceptual embodied intelligence cycle is:

```mermaid
flowchart LR
    A["Perception"] --> B["World Representation"]
    B --> C["Reasoning and Decision-Making"]
    C --> D["Planning"]
    D --> E["Physical Action"]
    E --> F["Environmental Feedback"]
    F --> A
    F --> G["Learning and Adaptation"]
    G --> C
    G --> D
```

Potential long-term research areas include:

- Embodied artificial intelligence.
- Intelligent autonomous agents.
- Adaptive robotic systems.
- Learning-based motion planning.
- World models for autonomous systems.
- Continual learning.
- Sim-to-real transfer.
- Human-robot interaction.
- Multi-agent robotic intelligence.
- Distributed autonomous systems.
- Safe and reliable autonomous decision-making.

The current project provides a foundational
platform for investigating how classical
search, incremental planning, environmental
perception, and machine learning can contribute
to increasingly intelligent autonomous systems.

### 20. Proposed Research Roadmap

| Phase | Research Focus | Proposed Extensions |
|---|---|---|
| Phase 1 | Extended classical planning | Conservative unknown-cell treatment, dynamic obstacles, ARA* |
| Phase 2 | Broader experimental evaluation | Additional datasets, statistical testing, resource profiling |
| Phase 3 | Intelligent perception | Probabilistic sensing, occupancy estimation, active exploration |
| Phase 4 | Machine learning | Learned heuristics, cost-to-go prediction |
| Phase 5 | Reinforcement learning | Sequential decision-making, adaptive navigation policies |
| Phase 6 | Hybrid intelligent planning | Classical search combined with learned decision-making |
| Phase 7 | Multi-agent systems | Collaborative navigation, distributed planning |
| Phase 8 | Robotics simulation | ROS 2, Gazebo, Nav2, continuous motion |
| Phase 9 | Physical robotics | Sensor integration, real-world navigation, hardware validation |
| Phase 10 | Physical AI | Embodied intelligence, adaptive autonomous systems |

The proposed phases represent potential research
directions rather than completed implementations
or committed delivery milestones.

### Long-Term Research Objective

The long-term objective is to investigate and
develop intelligent autonomous systems that
combine:

- Efficient heuristic search.
- Incremental search information reuse.
- Adaptive environmental perception.
- Learning-based decision-making.
- Reinforcement learning.
- Distributed intelligence.
- Multi-agent collaboration.
- Physically feasible robotic motion.
- Reliable autonomous operation.

The current comparative study establishes a
foundation for this broader research direction
by examining how reusable search computation
and environmental perception influence
autonomous navigation efficiency.

Future work aims to extend these principles
toward adaptive, intelligent, and physically
embodied autonomous systems.

---

## References

The theoretical foundations, algorithm implementations,
experimental methodology, and external benchmark
evaluation presented in this project are based on
established research in artificial intelligence,
heuristic search, incremental planning, and
autonomous navigation.

### 1. Foundational Research Papers

#### [1] A* Search Algorithm

Hart, P. E., Nilsson, N. J., and Raphael, B. (1968).
**A Formal Basis for the Heuristic Determination
of Minimum Cost Paths.**

IEEE Transactions on Systems Science and Cybernetics,
4(2), 100–107.

DOI: [10.1109/TSSC.1968.300136](https://doi.org/10.1109/TSSC.1968.300136)

**Relevance to this research:**

- Theoretical foundation of A* search.
- Heuristic-guided path planning.
- Evaluation function $f(n)=g(n)+h(n)$.
- Heuristic admissibility and optimality.
- Foundation for the Repeated A* baseline.

The Repeated A* implementation extends conventional
A* search into an autonomous navigation workflow
that performs fresh searches when previously
planned paths become invalid.

#### [2] D* Lite

Koenig, S., and Likhachev, M. (2002).
**D* Lite.**

Proceedings of the Eighteenth National Conference
on Artificial Intelligence (AAAI-02), 476–483.

**Relevance to this research:**

- Incremental heuristic search.
- Reuse of previous search information.
- Backward search from the goal.
- Maintenance of $g$ and $rhs$ values.
- Local state consistency.
- Incremental priority queue management.
- Efficient path repair following edge-cost changes.

This publication provides the primary theoretical
foundation for the D* Lite implementation and
its comparative evaluation against Repeated A*
and Adaptive A*.

#### [3] Adaptive A*

Koenig, S., and Likhachev, M. (2005).
**Adaptive A*.**

Proceedings of the Fourth International Joint
Conference on Autonomous Agents and Multiagent
Systems (AAMAS-05), 1311–1312.

**Relevance to this research:**

- Adaptive heuristic learning.
- Reuse of heuristic information across searches.
- Heuristic improvement following successful search.
- Repeated planning toward a fixed goal.
- Search under nondecreasing transition costs.

The Adaptive A* implementation uses the heuristic
update rule:

$$
h_{new}(s)=g(s_{goal})-g(s)
$$

This publication provides the theoretical foundation
for evaluating heuristic reuse as an alternative
to fresh heuristic search and incremental
search repair.

### 2. Additional Research and Future Extensions

#### [4] Anytime Repairing A* (ARA*)

Likhachev, M., Gordon, G. J., and Thrun, S. (2003).
**ARA*: Anytime A* with Provable Bounds on
Sub-Optimality.**

Advances in Neural Information Processing Systems,
Volume 16.

**Relevance to future research:**

- Anytime heuristic search.
- Bounded-suboptimal path planning.
- Progressive solution improvement.
- Computational budget-aware planning.
- Trade-offs between planning runtime and
  solution quality.

ARA* is identified as a potential extension
of the current autonomous navigation framework.

It is not implemented or experimentally evaluated
in the current research.

### 3. Benchmark Dataset Reference

#### [5] Grid-Based Pathfinding Benchmarks

Sturtevant, N. R. (2012).
**Benchmarks for Grid-Based Pathfinding.**

IEEE Transactions on Computational Intelligence
and AI in Games, 4(2), 144–148.

DOI: [10.1109/TCIAIG.2012.2197681](https://doi.org/10.1109/TCIAIG.2012.2197681)

**Relevance to this research:**

- Standardized pathfinding benchmark environments.
- External algorithm performance evaluation.
- Large-scale grid-based navigation.
- Controlled comparative experimentation.
- Reproducible navigation scenarios.

The external benchmark experiment uses the
Random512 map collection provided by the
Moving AI Lab.

### 4. External Dataset Resources

#### Moving AI Lab

**Grid-Based Pathfinding Benchmarks**

- Website: [Moving AI Lab](https://www.movingai.com/)
- Benchmark repository:
  [Grid-Based Pathfinding Benchmarks](https://www.movingai.com/benchmarks/grids.html)

The current research uses nine Random512 maps
with nominal obstacle densities of 10%, 20%,
and 30%.

The original benchmark maps and start-goal
scenarios are adapted to the project's
four-connected, uniform unit-cost movement model.

An independent BFS reference is computed instead
of directly using the original octile-distance
reference costs.

All original dataset ownership, attribution,
and applicable distribution terms remain with
their respective authors and providers.

### 5. Academic Course Resources

The project was developed as part of:

**CS5100 — Foundations of Artificial Intelligence**

- Institution: Northeastern University
- College: Khoury College of Computer Sciences
- Program: Master of Science in Artificial Intelligence
- Instructor: Professor Chris Amato
- Academic term: Fall 2026

The research builds upon foundational artificial
intelligence concepts covered throughout the course,
including:

- State-space representation.
- Uninformed search.
- Breadth-First Search.
- Heuristic search.
- A* search.
- Search optimality and completeness.
- Heuristic admissibility and consistency.
- Intelligent autonomous agents.
- Sequential decision-making.
- Reinforcement learning.

### 6. Software and Technical Documentation

The following software libraries and technical
resources support the implementation, experimental
evaluation, testing, and visualization framework.

| Resource | Purpose | Documentation |
|---|---|---|
| Python | Core implementation | [Python Documentation](https://docs.python.org/3/) |
| NumPy | Grid representation and numerical operations | [NumPy Documentation](https://numpy.org/doc/) |
| Pandas | Experimental data processing and analysis | [Pandas Documentation](https://pandas.pydata.org/docs/) |
| Matplotlib | Research plots and animations | [Matplotlib Documentation](https://matplotlib.org/stable/) |
| Pillow | Animated GIF generation | [Pillow Documentation](https://pillow.readthedocs.io/) |
| Pytest | Automated correctness testing | [Pytest Documentation](https://docs.pytest.org/) |
| Python heapq | Priority queue implementation | [heapq Documentation](https://docs.python.org/3/library/heapq.html) |
| Python time | Computational runtime measurement | [time Documentation](https://docs.python.org/3/library/time.html) |

### 7. References for Proposed Future Research

The following technical resources are relevant
to the proposed extension of the current
framework toward physical robotics, intelligent
autonomous agents, and Physical AI.

These technologies are not implemented in
the current research.

| Resource | Potential Research Application |
|---|---|
| [ROS 2](https://docs.ros.org/) | Robotic software integration and communication |
| [Gazebo](https://gazebosim.org/) | Physics-based robotic simulation |
| [Nav2](https://docs.nav2.org/) | Autonomous robotic navigation |
| [PyTorch](https://pytorch.org/) | Neural networks and learned heuristics |
| [Gymnasium](https://gymnasium.farama.org/) | Reinforcement learning environments |
| [Stable-Baselines3](https://stable-baselines3.readthedocs.io/) | Reinforcement learning implementations |

### 8. Research Foundation Summary

| Reference | Research Contribution | Project Status |
|---|---|---|
| Hart et al. (1968) | A* heuristic search | Implemented and evaluated |
| Koenig and Likhachev (2002) | D* Lite incremental search | Implemented and evaluated |
| Koenig and Likhachev (2005) | Adaptive A* heuristic learning | Implemented and evaluated |
| Likhachev et al. (2003) | ARA* anytime planning | Proposed future work |
| Sturtevant (2012) | Standardized pathfinding benchmarks | Integrated and evaluated |

The current research acknowledges the original
contributions of the researchers who developed
these algorithms and benchmark methodologies.

The contribution of this project is the independent
implementation, integration, controlled comparative
evaluation, and experimental analysis of established
search algorithms within a unified autonomous
navigation framework.

No claim is made regarding the original invention
of A*, D* Lite, Adaptive A*, or ARA*.

---

## Author

### Srinivas Chakravarthy Pothireddy

**Master of Science in Artificial Intelligence**  
Robotics and Agent-Based Systems Concentration  
Khoury College of Computer Sciences  
Northeastern University  
Boston, Massachusetts, United States

### Academic Project Information

| Attribute | Details |
|---|---|
| Project | Autonomous Robot Navigation in Partially Unknown Environments |
| Research Focus | Comparative Study of Repeated A*, D* Lite, and Adaptive A* |
| University | Northeastern University |
| College | Khoury College of Computer Sciences |
| Graduate Program | Master of Science in Artificial Intelligence |
| Concentration | Robotics and Agent-Based Systems |
| Course | CS5100 — Foundations of Artificial Intelligence |
| Instructor | Professor Chris Amato |
| Academic Term | Fall 2026 |
| Research Category | Artificial Intelligence, Robotics, and Autonomous Systems |
| Project Type | Comparative Experimental Research |

### Research Interests

- Artificial Intelligence.
- Physical AI and Embodied Intelligence.
- Robotics and Autonomous Systems.
- Intelligent Autonomous Agents.
- Heuristic Search and Path Planning.
- Incremental and Anytime Search Algorithms.
- Reinforcement Learning.
- Sequential Decision-Making.
- Multi-Agent Systems.
- Intelligent Distributed Systems.
- Machine Learning and Deep Learning.
- Adaptive Robotic Navigation.

### Professional Background

The author brings approximately a decade of
professional software engineering and engineering
leadership experience, with a background in
large-scale distributed systems, cloud computing,
microservices architecture, and enterprise
software engineering.

The current academic and research focus is
on extending this engineering experience into
artificial intelligence, robotics, intelligent
autonomous agents, reinforcement learning,
and Physical AI.

This research project represents an initial
step toward combining classical artificial
intelligence methodologies with scalable
engineering architectures and intelligent
autonomous systems.

---

## Acknowledgments

### Academic Guidance

The author expresses sincere gratitude to
**Professor Chris Amato**, Northeastern University,
for his instruction, guidance, and constructive
feedback throughout the CS5100 Foundations of
Artificial Intelligence course and the development
of this research project.

The initial research proposal focused on comparing
Repeated A* and D* Lite for autonomous navigation
in partially unknown environments.

Professor Amato's feedback encouraged the
exploration of additional incremental and
anytime search algorithms, including Adaptive A*
and Anytime Repairing A* (ARA*).

This guidance contributed to expanding the
comparative evaluation to include Adaptive A*
as a third planning algorithm.

Additional research directions suggested during
the project proposal review include:

- Evaluating conservative planning strategies
  in which unknown environmental cells are
  initially treated as blocked.
- Introducing moving obstacles and physically
  dynamic navigation environments.
- Investigating additional incremental and
  anytime planning algorithms.

These suggestions provide valuable directions
for extending the current research framework.

### Northeastern University

The author acknowledges Northeastern University
and the Khoury College of Computer Sciences
for providing the academic environment,
educational resources, and research opportunities
that supported the development of this project.

The project builds upon foundational artificial
intelligence concepts introduced throughout
the CS5100 course.

### Foundational Research Contributions

The author acknowledges the original researchers
whose contributions established the theoretical
foundations of the algorithms evaluated in
this project.

| Researchers | Contribution |
|---|---|
| Peter E. Hart, Nils J. Nilsson, and Bertram Raphael | A* Search |
| Sven Koenig and Maxim Likhachev | D* Lite |
| Sven Koenig and Maxim Likhachev | Adaptive A* |
| Maxim Likhachev, Geoffrey J. Gordon, and Sebastian Thrun | Anytime Repairing A* |
| Nathan R. Sturtevant | Grid-Based Pathfinding Benchmarks |

The current research builds upon these established
methodologies through implementation, integration,
controlled experimentation, and comparative
performance analysis.

### Moving AI Lab

The author acknowledges Nathan R. Sturtevant
and the Moving AI Lab for providing standardized
grid-based pathfinding benchmark datasets.

The availability of these datasets enables
large-scale experimental evaluation using
established navigation environments and
supports reproducible comparative research.

Dataset source:

[Moving AI Lab — Grid-Based Pathfinding Benchmarks](https://www.movingai.com/benchmarks/grids.html)

### Open-Source Software Community

The author acknowledges the developers,
maintainers, and contributors of the open-source
software libraries used throughout this project.

These include:

- Python.
- NumPy.
- Pandas.
- Matplotlib.
- Pillow.
- Pytest.

These technologies provide the computational,
analytical, testing, and visualization foundations
of the autonomous navigation framework.

---

## Research Artifacts

The project includes the following research
and engineering artifacts.

| Artifact | Description |
|---|---|
| Source Code | Complete autonomous navigation framework |
| Algorithm Implementations | Repeated A*, D* Lite, and Adaptive A* |
| Automated Test Suite | 164 automated correctness tests |
| Synthetic Benchmark Results | Scalability and sensing radius experiments |
| External Benchmark Results | Moving AI Random512 experiments |
| Experimental Metrics | 720 aggregated benchmark result records |
| Research Visualizations | 24 static comparative visualizations |
| Navigation Animations | 3 animated algorithm demonstrations |
| Project Documentation | Technical and research documentation |
| Research Presentation | Academic project presentation |
| Research Paper | Comparative research report in AAAI format, in preparation |

The research presentation and final research paper
will be linked here once their publication and
repository locations are finalized.

---

## Citation

If this project, its implementation, experimental
methodology, research findings, or generated
visualizations are used in academic research,
technical documentation, or related projects,
please acknowledge the original work.

### Research Repository

The source code, experimental framework, benchmark datasets,
automated correctness tests, experimental results, research
visualizations, and navigation animations are maintained in
the following GitHub repository:

**Repository:** [Autonomous Robot Navigation](https://github.com/srinivaspothireddy/autonomous-robot-navigation)

The repository supports research transparency, experimental
reproducibility, academic collaboration, and future extensions
in artificial intelligence, robotics, autonomous systems,
and Physical AI.

### Suggested Academic Citation

Pothireddy, S. C. (2026).
*Autonomous Robot Navigation in Partially Unknown
Environments: A Comparative Study of Repeated A*,
D* Lite, and Adaptive A* Algorithms.*

CS5100 Foundations of Artificial Intelligence,
Khoury College of Computer Sciences,
Northeastern University, Boston, Massachusetts,
United States.

Unpublished graduate research project.

### BibTeX Citation

```bibtex
@unpublished{pothireddy2026autonomous,
    author = {Pothireddy, Srinivas Chakravarthy},
    title = {Autonomous Robot Navigation in
             Partially Unknown Environments:
             A Comparative Study of Repeated A*,
             D* Lite, and Adaptive A* Algorithms},
    year = {2026},
    note = {Graduate research project,
            CS5100 Foundations of Artificial Intelligence,
            Khoury College of Computer Sciences,
            Northeastern University}
}
```

The citation metadata will be updated when a
permanent repository URL, archival identifier,
DOI, or formal publication reference becomes
available.

### Citing the Original Algorithms

Researchers using the underlying search algorithms
should also cite the corresponding original
research publications.

- Hart, Nilsson, and Raphael (1968) for A*.
- Koenig and Likhachev (2002) for D* Lite.
- Koenig and Likhachev (2005) for Adaptive A*.
- Likhachev, Gordon, and Thrun (2003) for ARA*,
  where applicable.
- Sturtevant (2012) for the Moving AI benchmark
  datasets.

Citing this project does not replace appropriate
attribution to the original algorithm researchers
or dataset providers.

---

## Research Contribution and Academic Disclaimer

This project was developed as a graduate academic
research project for CS5100 Foundations of
Artificial Intelligence at Northeastern University.

The research contribution consists of the
implementation, integration, comparative evaluation,
experimental analysis, and visualization of
established autonomous navigation algorithms.

The project does not claim original authorship
or invention of A*, D* Lite, Adaptive A*, or
Anytime Repairing A*.

The reported research findings are based on
controlled simulation experiments and should
be interpreted within the assumptions and
limitations documented in this repository.

The project has not undergone formal external
academic peer review.

Preparation of the research paper using the
AAAI publication format does not imply
publication, acceptance, endorsement, or
peer review by AAAI.

The views, interpretations, experimental findings,
and research conclusions presented in this project
are those of the author and do not necessarily
represent the official views of Northeastern
University, the Khoury College of Computer
Sciences, or the course instructor.

---

## License

Copyright © 2026 Srinivas Chakravarthy Pothireddy.

### Software License

[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

The original software implementation of this project
is licensed under the Apache License, Version 2.0.

You may obtain a copy of the license at:

https://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to
in writing, software distributed under the License
is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES
OR CONDITIONS OF ANY KIND, either express or implied.

See the License for the specific language governing
permissions and limitations under the License.

### Software License Scope

The Apache License 2.0 applies to the original
software implementation, including:

- Algorithm implementations.
- Autonomous navigation simulation framework.
- Synthetic environment generation.
- Dataset loading and processing modules.
- Benchmark execution framework.
- Experimental analysis scripts.
- Visualization and animation generation scripts.
- Automated correctness tests.
- Command-line interface.
- Demonstration scripts.

The license permits academic and commercial use,
modification, and redistribution, subject to
the terms of the Apache License 2.0.

### License and Attribution Files

- [Apache License 2.0](LICENSE)
- [Copyright and Attribution Notice](NOTICE)
- [Dataset Attribution and License](datasets/DATASET_LICENSE.md)
- [Dataset Integrity Checksums](datasets/SHA256SUMS.txt)

### Third-Party Software

Third-party software libraries used by this
project remain subject to their respective
software licenses.

The Apache License 2.0 applied to the original
project software does not supersede or replace
third-party licensing requirements.

### External Benchmark Datasets

The Moving AI benchmark datasets are made available
under the Open Data Commons Attribution License
(ODC-By).

- [Original Dataset Source](https://www.movingai.com/benchmarks/grids.html)
- [Open Data Commons Attribution License](https://opendatacommons.org/licenses/by/1-0/)
- [Dataset Attribution and License](datasets/DATASET_LICENSE.md)
- [Dataset Integrity Checksums](datasets/SHA256SUMS.txt)

The repository is configured to include only the
nine Random512 maps and nine corresponding scenario
files required to reproduce the current external
benchmark experiments.

All other downloaded benchmark files are excluded
from version control.

The Apache License 2.0 does not supersede the
original dataset license or any applicable
third-party rights.

Dataset integrity can be verified from the
project root using:

```bash
shasum -a 256 -c datasets/SHA256SUMS.txt
```

All original dataset attribution and applicable
licensing requirements must be preserved.

### Research Publications and Documentation

The Apache License 2.0 applies specifically
to the original software implementation.

Separate licensing terms for the following
research artifacts have not yet been assigned:

- Research documentation.
- Experimental result datasets.
- Generated research visualizations.
- Navigation animations.
- Academic research presentation.
- AAAI-format research paper.

Rights in these materials are reserved to the
extent held by the author, subject to applicable
third-party rights and institutional requirements.

Separate licensing terms may be established
as part of a future research release.

### Academic Attribution

Researchers using this project in academic work
are encouraged to cite the original research
project and the corresponding foundational
algorithm publications.

Please refer to the Citation and References
sections for academic citation information.

Academic citation is encouraged independently
of the software license requirements.

---

## Contact and Collaboration

The author welcomes academic discussions,
technical feedback, and potential research
collaboration in areas including:

- Artificial Intelligence.
- Physical AI.
- Robotics and Autonomous Systems.
- Autonomous Navigation.
- Reinforcement Learning.
- Intelligent Agents.
- Multi-Agent Systems.
- Intelligent Distributed Systems.
- Classical and Learning-Based Planning.

Potential collaboration opportunities include
extending the current framework toward dynamic
environments, intelligent perception, hybrid
search and learning architectures, robotics
simulation, and physical robotic systems.

Professional contact information and research
profile links will be provided as part of the
final public repository release.

---


## Project Status

| Component | Status |
|---|---|
| Repeated A* implementation | Completed |
| D* Lite implementation | Completed |
| Adaptive A* implementation | Completed |
| Autonomous navigation simulator | Completed |
| Synthetic environment generation | Completed |
| External benchmark integration | Completed |
| Automated correctness testing | Completed — 164 tests passed |
| Synthetic scalability experiments | Completed — 540 algorithm executions |
| Sensing radius experiments | Completed — 1,215 algorithm executions |
| External benchmark experiments | Completed — 405 algorithm executions |
| Overall experimental evaluation | Completed — 240 configurations, 2,160 algorithm executions |
| Experimental analysis | Completed — 720 aggregated result records |
| Final numerical source verification | Completed |
| Experimental result artifacts | Completed — 24 CSV files |
| Static research visualizations | Completed — 24 PNG files |
| Navigation animations | Completed — 3 GIF files |
| Command-line interface | Completed |
| Academic project presentation | Completed |
| Software license selection | Completed — Apache 2.0 |
| Software LICENSE and NOTICE review | Completed |
| Dataset licensing and attribution documentation | Completed |
| Original dataset archive notice verification | Pending confirmation |
| Dataset integrity checksum verification | Completed — 18 files |
| Dependency compatibility verification | Completed |
| Isolated environment validation | Completed — fresh GitHub clone |
| Research reproducibility verification | Completed — fresh GitHub clone |
| README documentation | Completed |
| README relative link validation | Completed — 37 links passed |
| Local filesystem path review | Completed |
| Credential and sensitive information review | Completed — preliminary scan |
| Repository privacy and security review | Completed — local review |
| Git exclusion verification | Completed |
| Academic citation metadata | Completed — CFF 1.2.0 |
| Local Git repository initialization | Completed |
| GitHub repository creation | Completed — Private |
| GitHub remote configuration | Completed |
| Initial GitHub repository upload | Completed |
| GitHub repository structure verification | Completed |
| GitHub README rendering verification | Completed |
| GitHub research artifact verification | Completed — 51 research artifacts |
| GitHub academic citation functionality | Completed — APA and BibTeX |
| GitHub topics and About configuration | Completed |
| Original dataset archive notice verification | Completed |
| GitHub repository creation | Completed |
| Final release readiness verification | Completed |
| Repository cleanup and publication | Completed |
| Public GitHub repository publication | Completed |
| Official research software release | v1.0.0 — December 12, 2026 |
| AAAI-format research paper | In progress |
| Research paper publication and archival | Planned |
| Physical robotics integration | Future research |
| Reinforcement learning integration | Future research |

---

## Final Research Statement

Efficient autonomous navigation requires more
than identifying a feasible path toward a goal.

It requires the ability to reason under
incomplete environmental knowledge, adapt
to newly discovered information, reuse
previous computational effort, and make
effective sequential decisions.

This research demonstrates how classical
heuristic search, incremental search repair,
and adaptive heuristic learning contribute
to autonomous navigation under controlled
simulation conditions.

The framework establishes a foundation for
future research combining artificial
intelligence, robotics, reinforcement
learning, distributed intelligence, and
Physical AI.

---

<div align="center">

**Autonomous Robot Navigation in Partially Unknown Environments**

*A Comparative Study of Repeated A\*, D\* Lite, and Adaptive A\* Algorithms*

**Srinivas Chakravarthy Pothireddy**

Master of Science in Artificial Intelligence  
Khoury College of Computer Sciences  
Northeastern University

**Fall 2026**

Artificial Intelligence | Robotics | Autonomous Systems | Physical AI

</div>

