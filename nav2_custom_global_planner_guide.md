# Adding a Custom Global Planner Plugin in Nav2 (ROS 2 Jazzy)

Nav2's `planner_server` loads global planners dynamically through `pluginlib` against the `nav2_core::GlobalPlanner` interface. To integrate your own algorithm (A\*, Dijkstra, Theta\*, RRT, etc.), build a C++ plugin package and point `planner_server` to it in your Nav2 parameters YAML. 

## Core Concepts Explained

* **`nav2_core::GlobalPlanner`** .

* **`.hpp` file** declarations).

* **`.cpp` file** (actual algorithm).

* **`global_planner_plugin.xml`(tells Nav2 where to find your plug).

### 1. `nav2_core::GlobalPlanner`

* **`nav2_core`** is a built-in ROS 2 package and C++ namespace containing Nav2's standard plugin interfaces (`GlobalPlanner`, `Controller`, `Smoother`, etc.).

* **`GlobalPlanner`** is a C++ **abstract base class** shipped with Nav2. It contains **no planning algorithm**.

* It declares 5 **pure virtual functions** (`= 0`) with empty bodies:

  1. `configure(...)` — runs once at startup (grabs costmap pointer, reads YAML parameters).

  2. `activate()` — runs when `planner_server` becomes active.

  3. `createPlan(...)` — runs on every goal and replan (\~1 Hz). **Your algorithm lives here.**

  4. `deactivate()` — runs when `planner_server` leaves the active state.

  5. `cleanup()` — runs on shutdown to release resources.

* **Key Mental Model:** You do *not* call these 5 functions yourself. You **inherit** the empty contract, **implement (`override`)** their code bodies in your class, and **`planner_server` calls them** at runtime (runtime polymorphism).

### 2. The `.hpp` File (C++ Header / Blueprint)

Located at `include/<package_name>/<planner>.hpp` (e.g., `include/simple_astar_planner/astar_planner.hpp`).

* Declares your class inheriting from `nav2_core::GlobalPlanner`:

  ```
  namespace simple_astar_planner
  {
    class AStarPlanner : public nav2_core::GlobalPlanner
    {
      public:
        void configure(...) override;
        void cleanup() override;
        void activate() override;
        void deactivate() override;
        nav_msgs::msg::Path createPlan(...) override;
  
      private:
        bool isCellBlocked(unsigned int mx, unsigned int my); // Custom helper (no override)
        // Member variables: costmap_, node_, logger_, allow_unknown_, cost_weight_, etc.
    };
  }
  
  ```


### 3. The `.cpp` File (C++ Source / Engine)

Located at `src/<planner>.cpp` (e.g., `src/astar_planner.cpp`).

* Includes your header: `#include "simple_astar_planner/astar_planner.hpp"`.

* Contains the actual C++ code bodies for all 5 lifecycle/planning methods (plus any private helper functions).

* Ends with the `pluginlib` export macro so your class can be instantiated dynamically from the compiled `.so` library:

  ```
  #include "pluginlib/class_list_macros.hpp"
  PLUGINLIB_EXPORT_CLASS(simple_astar_planner::AStarPlanner, nav2_core::GlobalPlanner)
  
  ```

* **Note:** You can edit the A\* math inside `createPlan()` without touching `global_planner_plugin.xml` or your YAML file—just rebuild the plugin package.

### 4. `global_planner_plugin.xml` (Plugin Discovery Metadata)

Allows `pluginlib` and `planner_server` to find your compiled `.so` library at runtime without scanning every library on disk.

```
<library path="simple_astar_planner">
  <class
    name="simple_astar_planner::AStarPlanner"
    type="simple_astar_planner::AStarPlanner"
    base_class_type="nav2_core::GlobalPlanner">
    <description>Custom A* global planner plugin for Nav2.</description>
  </class>
</library>

```

#### Rules for XML Attributes (What Must Match What)

| Attribute | Can you pick any name? | Strictly tied to | Example if renamed | 
| ----- | ----- | ----- | ----- | 
| **`<library path="...">`** | No *(matches CMake)* | The resolved target name in `add_library(...)` in `CMakeLists.txt` (without `lib` or `.so`). | `path="planner_lib"` (for `libplanner_lib.so`) | 
| **`name="..."`** | **Yes** | Any unique lookup label you pick. Must match **`plugin:` in your Nav2 YAML** identically. *(Optional: defaults to `type` if omitted.)* | `name="mars_astar_v1"` | 
| **`type="..."`** | No *(matches C++)* | Exact C++ **`namespace::ClassName`** in `.hpp`, `.cpp`, and `PLUGINLIB_EXPORT_CLASS(...)` (character-for-character, case-sensitive). | `type="path_algos::GridAStar"` | 
| **`base_class_type="..."`** | No | Always `nav2_core::GlobalPlanner` for `planner_server` plugins. | `base_class_type="nav2_core::GlobalPlanner"` | 

#### How `<library path="...">` Resolves from `CMakeLists.txt`

CMake resolves variables before building the library, so the value flows through like this:

```
project(simple_astar_planner)           ->  PROJECT_NAME = simple_astar_planner
set(library_name ${PROJECT_NAME})       ->  library_name = simple_astar_planner
add_library(${library_name} SHARED ...) ->  compiles libsimple_astar_planner.so
global_planner_plugin.xml               ->  <library path="simple_astar_planner">

```

* Always put the **resolved value** (`simple_astar_planner`) in the XML—never the literal CMake variable name (`library_name`), because XML does not read CMake variables.


#### Notes on `type="namespace::ClassName"`

* Must match your `.hpp` (`namespace` + `class`), `.cpp` (`PLUGINLIB_EXPORT_CLASS`), and XML `type` identically.

* For nested namespaces, chain them all: `outer::inner::ClassName`.

* If you have no namespace, write just `ClassName`.

> **Important:** Setting `name` and `type` to the same `"package_name::ClassName"` string is the standard ROS 2 convention to avoid name collisions, even though `name` can technically be anything you want as long as it matches your YAML `plugin:` value.

## Plugin Package Structure

```
<package_name>/                         # e.g., simple_astar_planner
├── include/
│   └── <package_name>/
│       └── astar_planner.hpp           # Class declaration & interface
├── src/
│   └── astar_planner.cpp               # Algorithm & pluginlib export
├── CMakeLists.txt                      # Build, link, register & install rules
├── global_planner_plugin.xml           # pluginlib lookup metadata
└── package.xml                         # Dependencies & nav2_core export tag

```

> **Watch the header path:** Always nest the `.hpp` file inside `include/<package_name>/`, not directly inside `include/`, so `#include "<package_name>/astar_planner.hpp"` resolves cleanly.

## Complete 8-Step Workflow

### Inside the Plugin Package

1. **Create the header file (`include/<package_name>/<planner>.hpp`)**
   Declare your class inheriting from `nav2_core::GlobalPlanner` and override the 5 required virtual methods. Add private member variables and helper function declarations here.

2. **Create the source file (`src/<planner>.cpp`)**
   Implement the 4 lifecycle methods (`configure`, `activate`, `deactivate`, `cleanup`) and write your planning algorithm inside `createPlan()`. Export the class at the bottom using `PLUGINLIB_EXPORT_CLASS`.

3. **Create the plugin descriptor (`global_planner_plugin.xml`)**
   Map the compiled library (`path`), YAML lookup ID (`name`), C++ class (`type`), and `base_class_type="nav2_core::GlobalPlanner"`.

4. **Update `package.xml`**
   Add `<depend>` tags for `rclcpp`, `rclcpp_lifecycle`, `nav2_core`, `nav2_costmap_2d`, `nav2_util`, `nav_msgs`, `geometry_msgs`, `tf2_ros`, and `pluginlib`. Register your XML inside `<export>`:

   ```
   <export>
     <build_type>ament_cmake</build_type>
     <nav2_core plugin="${prefix}/global_planner_plugin.xml" />
   </export>
   
   ```

5. **Update `CMakeLists.txt`**

   

6. **Switch `plugin:` in your Nav2 params YAML**
   Under `planner_server.ros__parameters.GridBased`, set `plugin:` to match the `name` in `global_planner_plugin.xml`. Remove unused parameters from the previous planner and match types strictly (e.g., use `2.0` float/double instead of `2` integer when the C++ parameter is declared as a `double`):

   ```
   planner_server:
     ros__parameters:
       use_sim_time: true
       expected_planner_frequency: 1.0
       planner_plugins: ["GridBased"]
       costmap_update_timeout: 1.0
       GridBased:
         plugin: "simple_astar_planner::AStarPlanner"
         allow_unknown: true
         cost_weight: 2.0
   
   ```

