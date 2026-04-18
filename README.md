# Lego Robot

This is a (currently) simple robot designed to function as a pick and place machine for legos. It works by receiving controls over a serial from the host computer (which can be just my laptop) to a Pi Pico, and then from there it computes the inverse kinematics and moves the servos to pick up (through a vacuum tube) and place down the items. 

I made this mainly to see if I could. I love making and designing legos, but sometimes I really don't want to assemble them. My end goal is to scale this up eventually to be able to mass produce large lego cities almost autonomously. Additionally, I want to create a separate version of this for more complicated assemblies that require a smaller arm to place stuff one by one.

To wire it up: ![image](https://stasis.hackclub-assets.com/images/1776478434341-tii66k.png)
The entire thing: ![image](https://stasis.hackclub-assets.com/images/1776478984400-upj48h.png)