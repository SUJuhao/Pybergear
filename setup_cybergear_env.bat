@echo off
conda create -y -n cybergear_env python=3.11 numpy matplotlib pyserial pandas pyside6=6.8.3
echo To activate the environment, run: conda activate cybergear_env
pause
