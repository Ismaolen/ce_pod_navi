# CE2025SS_CePod_Team_3 <!-- omit in toc -->

This is the repository of Team 3 of the SS2025 M9 CE-Project 1 and WS2025/2026 M14 CE-Project 2 course.
This project aims to develop an autonomous hockey game between two robots.

The purpose of this document is to provide an overview of the project and describe the general principles of collaboration within the project.

## Table of Contents <!-- omit in toc -->

- [Introduction](#introduction)
- [Milestones](#milestones)
- [Project Team](#project-team)
- [Way of Working](#way-of-working)
  - [Tools](#tools)
  - [Configuration Management](#configuration-management)
  - [Version Control](#version-control)
  - [Naming Conventions](#naming-conventions)
  - [Communication](#communication)
    - [Regular Meetings](#regular-meetings)
    - [Discord Developer Group](#discord-developer-group)

## Introduction

The robots use three omnidirectional wheels for movement, which allows them to move in any direction without changing their orientation.

They are equipped with a Raspberry Pi 5, which runs ROS 2 and handles the high-level control of the robots. \
The Raspberry Pi is connected to a STM32 microcontroller, which performs real-time tasks, such as controlling the motors.

For tracking the robots and the puck, an OptiTrack system is used.

## Milestones

The main goal of this project is to create a fully autonomous hockey game between two robots.

To achieve this goal, the project defines milestones, where each milestone represents a significant step towards reaching the main goal.
As the project progresses, milestones will be added or updated in accordance with the current project progress.

- [Milestone 1: Initial Setup](docs/milestones/m1_initial_setup.md)
- [Milestone 2: Basic ROS Integration](docs/milestones/m2_basic_ros_integration.md)
- [Milestone 3: Basic Tracking](docs/milestones/m3_basic_tracking.md)
- [Milestone 4: Basic Positioning](docs/milestones/m4_basic_positioning.md)
- [Milestone 5: Game Logic and Architecture Definition](docs/milestones/m5_game_logic_and_architecture_definition.md)

## Project Team

- Tommy Affeld (595834)
- Dustin Eikmeier (569494)
- Ibrahim Khaled (596191)
- Ruben Kemadjou Nana (581183)
- Pélagie Christelle Puemo (560318)

## Way of Working

This section describes the way of working within this project.
Is it imperative that these principles are followed to ensure a well organized and smooth collaboration for optimal project success.

### Tools

The project uses or recommends the following tools for collaboration:

- **HTW GitLab**: Project repository and issue tracking
- **Visual Studio Code**: Recommended code editor
  - To install the recommended extensions:
    - Press `Ctrl + Shift + X` to open the extensions view
    - Click the filter icon and select "Recommended"
    - Install all
- **Markdown**: Documentation format
  - All project documentation shall be written in Markdown format
  - Helpful Cheatsheet: [Markdown CheatSheet](https://www.markdownguide.org/cheat-sheet/)

### Configuration Management

Configuration management is handled through the GitLab repository.
The repository will contain all project documentation, source code, and other artifacts.

The work is organized into **issues**, which are tracked in the GitLab issue tracker.
Issues are assigned to a team member which is responsible for the timely completion of the task.
Every task must be documented in an issue.
No work shall be completed without a tracking issue.

The project **Wiki** is used to document credentials and other possibly fast changing information that is not part of the source code.

### Version Control

The version control system used for the project is **Git**.
The project repository is hosted on [HTW GitLab](https://gitlab.htw-berlin.de/ce-projects/ce-projects-students/ce2025ss_cepod_team_3).

The repository follows the following branching model to ensure a clean and organized development process:

- **main**: The main branch holds the latest version of the project. The main branch is protected and can only be modified through merge requests. The lifetime of the main branch is infinite.
- **Feature Branches**: Feature branches are used for development and bug fixes. Each feature branch shall be linked to an issue and branch from the latest version on the main branch. Merge requests are used to merge feature branches into the main branch. After a merge request is completed, the corresponding feature branch will be deleted.

There are branch policies in place to ensure no unintended changes can be made to the main branch:

- Pushing to the main branch is prohibited. All changes to this branch must be made through a merge request.
- Merge requests must be approved by at least one team member who is not the author.
- All comment threads and change requests on merge requests must be resolved before the merge request can be completed.

The process of developing a new feature could look like this:

```mermaid
flowchart TB
  A --> B
  B --> C
  C --> D
  D --> E
  E --> F
  F --> G
  G -->|Loop until all comments are resolved| F
  G -->|Everything acceptable| H
  H --> I
  subgraph Developer
    A[Assigned to Issue]
    B[Create Feature Branch from Issue]
    C[Implement Feature]
    D[Push and Create Merge Request]
    F[Respond to Comments and Update Merge Request]
    I[Merge into Main Branch]
  end
  subgraph Team
    E[Review Merge Request → Comment and Request Changes]
    G[Re-review Merge Request → Resolve Comments and Change Requests if acceptable or request further changes]
    H[Approve Merge Request]
  end
```

### Naming Conventions

Documentation files shall be named in lowercase with underscores as word separators, e.g. `00_install_ubuntu.md`.

### Communication

#### Regular Meetings

The team meets each Friday in person at the HTW.
The attendance is mandatory for all team members.
The meeting is used to discuss the current project status, plan the next steps, and resolve any issues that may arise.

#### Discord Developer Group

The Discord group is used for short alignment messaging between developers. \
The response time shall be below 48 h, ideally below 24 h.
