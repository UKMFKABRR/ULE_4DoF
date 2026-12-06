#!/usr/bin/env python
# license removed for brevity
from tkinter import *
import subprocess

def run():
    subprocess.run(["roslaunch", "ule_assembly_description", "gazebo.launch"])

def run1():
    subprocess.run(["roslaunch", "ule_assembly_description", "controller.launch"])

def run2():
    subprocess.run(["rosrun", "ule_python", "main.py"])


root = Tk()
Button(root, text="Click to run Gazebo", command=run).pack()
Button(root, text="Click to run Controller", command=run1).pack()
Button(root, text="Click to run Hand Detection", command=run2).pack()
root.mainloop()
