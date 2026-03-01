# AI Pathfinding Agent
### AI 2002 — Artificial Intelligence | Assignment 02
**NUCES FAST — Chiniot Faisalabad Campus**

---

## 📋 Overview
A Dynamic Pathfinding Agent that navigates a grid-based environment using Informed Search Algorithms. The agent can handle real-time obstacles and re-plan its path dynamically.

---

## 🚀 How to Run

### Step 1 — Install Python 3.11
Download from: https://www.python.org/downloads/release/python-3119/

### Step 2 — Install Dependencies
```bash
pip install pygame
```

### Step 3 — Run the Program
```bash
python AI_02.py
```

---

## 🎮 Controls

| Key | Action |
|-----|--------|
| `SPACE` | Run selected algorithm |
| `D` | Toggle Dynamic mode ON/OFF |
| `G` | Generate new random map |
| `R` | Reset grid |
| `M` | Go back to Menu |
| `Left Click` | Place wall |
| `Right Click` | Remove wall |

---

## 🧠 Algorithms Implemented

### 1. Greedy Best-First Search (GBFS)
- Uses only heuristic: `f(n) = h(n)`
- Fast but not guaranteed optimal
- Good for quick solutions

### 2. A* Search
- Uses: `f(n) = g(n) + h(n)`
- Optimal and complete
- Slower but finds best path

---

## 📐 Heuristic Functions

### Manhattan Distance
```
h(n) = |x1 - x2| + |y1 - y2|
```
Best for 4-directional movement

### Euclidean Distance
```
h(n) = sqrt((x1-x2)² + (y1-y2)²)
```
Best for straight-line estimation

---

## 🎨 Color Guide

| Color | Meaning |
|-------|---------|
| 🟢 Bright Green | Start Node |
| 🔴 Bright Red | Goal Node |
| ⬜ White | Final Path |
| 🟡 Yellow | Frontier Nodes |
| 🔵 Blue | Visited Nodes |
| ⬛ Dark Grey | Wall/Obstacle |
| ⬜ White dot | Agent |

---

## ⚙️ Features
- ✅ Dynamic Grid Sizing (15x15, 20x20, 25x25)
- ✅ Random Map Generation with density control
- ✅ Interactive wall placement/removal
- ✅ Real-time dynamic obstacles
- ✅ Automatic re-planning when path blocked
- ✅ Metrics Dashboard (Nodes, Cost, Time)
- ✅ Menu screen for easy configuration

---

## 📦 Dependencies
```
pygame==2.6.1
Python 3.11+
```

---

## 👤 Student Info
- **Course:** AI 2002 — Artificial Intelligence
- **Semester:** Spring 2026
- **Campus:** NUCES FAST Chiniot-Faisalabad
