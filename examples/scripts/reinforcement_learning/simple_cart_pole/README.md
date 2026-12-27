# Example for Reinforcement Learning (RL) With Gazebo

This demo world shows you an example of how you can use SDFormat, Stable Baselines 3 and Gazebo to perform RL with python.
We start with a very simple cart-pole world. This world is defined in our sdf file `cart_pole.sdf`. It is analogous to the cart-pole world in gymnasium.

## Create a VENV

First create a virtual environment using python,
```
python3 -m venv venv
```
Let's activate it and install stablebaselines3 and pytorch.
```
. venv/bin/activate
```

Lets install our dependencies
```
pip install stable-baselines3[extra]
```
For visualization to work you will also need to:
```
pip uninstall opencv-python
pip install opencv-python-headless
```
This is because `opencv-python` brings in Qt5 by default.

In the same terminal you should add your gazebo python install directory to the `PYTHONPATH`.
If you built gazebo from source in the current working directory this would be:
```
# cd to the colcon workspace where you built gazebo
cd <path_to_colcon_workspace>
export PYTHONPATH=$PYTHONPATH:`pwd`/install/lib/python
. install/setup.bash
```

You will also need to set PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION to python due to version
mismatches.
```
export PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python
```


## Alternative: use Pixi

Instead of the virtual environment above, you can use [Pixi](https://pixi.sh) to
install Gazebo and the Python dependencies from conda-forge. You don't need an
existing Gazebo installation or any of the VENV steps.

This setup supports Linux x86-64 only. It was tested with Gazebo Sim 10.8.0 (Jetty)
from conda-forge, but `pixi.toml` allows any 10.x release (`gz-sim = "10.*"`). This
repository does not include a `pixi.lock`, so a new installation can get a newer
10.x release and newer versions of the Python dependencies.

Pixi does not build or use the Gazebo sources in this repository, so this setup won't
pick up changes from the Gazebo Sim 11 development branch.

First [install Pixi](https://pixi.sh/latest/installation/). Then, from the root of
this repository, install the environment:
```
cd examples/scripts/reinforcement_learning/simple_cart_pole
pixi install
```
The download is large: the environment and package cache take several gigabytes.

To see the environment, launch the world:
```
pixi run world
```

Close Gazebo, then train the policy:
```
pixi run train
```

To run your own commands in the environment, start an interactive shell.
Press Ctrl-D to leave the environment.
```
pixi shell
```

`pixi run world` needs a graphical display. `pixi run train` trains without one, but
the script then opens the Gazebo GUI to show the trained policy. Without a display,
the GUI process fails with a Qt error at that point, even though training succeeded.

If you have sourced a ROS or Gazebo installation, its `PYTHONPATH` can make Python
import the wrong Gazebo bindings, and its `GZ_CONFIG_PATH` can make `gz sim` run the
wrong Gazebo version. `pixi.toml` therefore clears `PYTHONPATH` and points
`GZ_CONFIG_PATH` to the Pixi environment. This only applies inside the Pixi
environment, so your own shell is not changed.

## Exploring the environment

You can see the environment by using `gz sim cart_pole.sdf`.

## Perform RL

To perform RL take a look at `cart_pole_env.py`. We simply subclass `gym.Env` and
create a new gazebo system. Close any instance of gazebo you may be running.
To run the script, in your terminal with the venv sourced run:
```
python3 cart_pole_env.py
```
