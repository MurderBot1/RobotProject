@echo off
cd /d C:\Users\Trent\.capy\worktrees\jam_01MA1BZF6SCPRKDH3D51N6QHYP
if not exist captures mkdir captures
start /wait "" bin\Release\RobotGame.exe --size=2560x1440 --frames=40 --capture captures\set
echo done
