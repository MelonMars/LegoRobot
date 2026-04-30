# Lego Robot

This is a (currently) simple robot designed to function as a pick and place machine for legos. It works by receiving controls over a serial from the host computer (which can be just my laptop) to a Pi Pico, and then from there it computes the inverse kinematics and moves the servos to pick up (through a vacuum tube) and place down the items. 

I made this mainly to see if I could. I love making and designing legos, but sometimes I really don't want to assemble them. My end goal is to scale this up eventually to be able to mass produce large lego cities almost autonomously. Additionally, I want to create a separate version of this for more complicated assemblies that require a smaller arm to place stuff one by one.

To wire it up: [![image](https://stasis.hackclub-assets.com/images/1776478434341-tii66k.png)](https://stasis.hackclub-assets.com/images/1777512090061-kvzmdf.png)
The diagram software (Fritzing) does not support netclasses or anything, and it should be pretty simple to read. It's just a raspberry pi connected to 3 servos and a power supply, alongside a relay. It shouldn't take more than 5 minutes to wire up.
The entire thing: ![image](https://stasis.hackclub-assets.com/images/1776478984400-upj48h.png)

| Name                                      | Purpose                                                                 | Qty | Price   | Link                                                                                                           |
|-------------------------------------------|-------------------------------------------------------------------------|-----|---------|----------------------------------------------------------------------------------------------------------------|
| Hose                                      | For connecting the gripper to the vacuum                                | 1   | $6.30   | [Link](https://www.amazon.com/uxcell-Silicone-Flexible-Silicon-Transfer/dp/B07PPWJYQZ?sr=8-4)              |
| Vacuum                                    | This is for generating the vacuum for lifting up the legos             | 1   | $21.00  | [Link](https://bodenpumpstore.com/products/12v-micro-diaphragm-vacuum-pump-bd-04v-bodenflo?variant=45646925725888) |
| Hose Barb Fitting Reducer 1/8" to 1/16"  | For converting the output of the vacuum and hose of 1/8" ID to 1/16" ID | 1   | $11.00  | [Link](https://www.coleparmer.com/i/cole-parmer-hose-barb-fitting-straight-reducer-animal-derivative-free-polypropylene-cleanroom-packed-1-8-id-x-1-16-id-10-pk/5010881) |
| M3 barb gasket                            | For connecting the suction cup to the hose                              | 1   | $3.67   | [Link](https://palmerspursuit.com/products/m3-barb-with-gasket-1)                                           |
| Ball Linkages                             | This allows gravity to ensure that the parallelogram linkage is maintained | 12  | $90.00  | [Link](https://www.mcmaster.com/products/ball-ends/rod-ends-2~/internally-threaded-ball-joint-rod-ends~~/) |
| DS3218MG                                  | This powers the 3 biceps that allow it to fully work                    | 3   | $103.50 | [Link](https://www.amazon.com/Replacement-Waterproof-Digital-Climbing-DS3218MG/dp/B09WF5Q87W?sr=8-17)       |
