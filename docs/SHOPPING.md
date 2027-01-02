# Shopping list

Prices in CAD, checked on 2026-12-29 and 30. **Orders 1 to 3 were placed on 2026-12-30.** The total is about **395 to 445 CAD** with tax, shipping and spares.

| Order | When | Parts | Shipping | With 13% HST |
|---|---|---|---|---|
| 1. Rotor Village (Manitoba) | ordered | 119.10 | 15.03 | **151.57** |
| 2. Amazon.ca, motors | ordered | 33.85 | free | **33.85**, no tax at checkout |
| 3. DigiKey Canada, ESP32 and its pins | arrived | 25.89 | 15.00 | **46.21** |
| 4. Spare motor set | after the motor test | 20 to 34 | not checked | about 23 to 38 |
| 5. JLCPCB, boards with all parts soldered on | after the motor test | | | 130 to 155, ESTIMATE |
| 6. Screws and wire, if you have none | any time | | | 10 to 20, ESTIMATE |

## When the parts arrive
Check each box against the lists below. Two things to look at first:
- **Motors:** one set was ordered, so 4 motors, 2 CW and 2 CCW, and 4 propellers of 75 mm.
- **Flow sensor cable:** probably in the box, not confirmed. Rotor Village lists only the sensor. [Another shop's manual](https://www.rotorama.cz/assets/docs/244d757fe90b4e41882c907537198667/50812-1/manual-mtf-02p-en.pdf) lists three cables, one of them SH1.0-4P to SH1.0-4P, 15 cm, which is ours. A buyer at [MicoAir's own store](https://store.micoair.com/product/mtf-02p/) also got three. It is not needed before the board is here.

**Both battery wires are red.** Wrap black tape around both ends of one piece before soldering, and always use that one for minus. Check + and - with a multimeter before a battery goes in.

**Sizes the printed frame relies on.** All from listings, none measured. If a part is swapped for another one, compare these first, then change `sim/parts.py` and rebuild the frame.

| Part | Size we assume | Room in the frame |
|---|---|---|
| Motor | 8.5 mm across, 20 mm long | 8.5 mm hole. The fit gauge tries 8.4, 8.5 and 8.6 |
| Battery | 58 x 18 x 6.2 mm | 19 mm wide and 9.2 mm high, open at both ends |
| Flow sensor | 21.6 x 16 x 6.5 mm | 0.3 mm on each side |

**Small parts still to buy.** Only the cable tie and strong tape are needed for the motor test. Screws, foam and foam tape wait until the board arrives. Buy them locally, RidgidWare first. Its stock and holiday hours are not confirmed.
- **Screws:** 12 mm long now, because the board sits on 3 mm of foam. Rotor Village's 8 mm ones are too short for 6 mm of thread. Do not take DigiKey's 97791003111: it is nylon and cannot cut a thread.
- **Foam** instead of the O-rings: soft, 3 mm thick. `DESIGN.md` says why, and how to test a piece on the kitchen scale.

**Still open:** the tools under "You also need". The lab power supply matters most. Without it, the motor test needs a battery plug soldered to wires.

What was checked, and what could not be, is in [DECISIONS.md](DECISIONS.md), "Design check before ordering the parts".

## 1. Rotor Village
Shipping is a quote by Canada Post.

| Part | Qty | Price | Stock |
|---|---|---|---|
| [MicoAir MTF-02P flow and range sensor](https://rotorvillage.ca/micoair-mtf-02p-optical-flow-6m-range-lidar/) | 1 | 29.99 | 9 |
| [GNB 530 mAh 1S battery, A30 plug](https://rotorvillage.ca/gnb-530mah-1s-90c-a30/) | **4** | 30.36 | 45 |
| [BetaFPV 6-port 1S charger](https://rotorvillage.ca/betafpv-6-port-1s-charger-ph2-0-bt2-0/), needs a USB-C power adapter | 1 | 28.99 | 18 |
| [BT2.0 plugs, 5 pairs](https://rotorvillage.ca/betafpv-bt2-0-power-connector-5-pairs/), fit the A30 plug | 1 | 11.99 | 5 |
| [LiPo storage bag](https://rotorvillage.ca/rvs-lipo-storage-bag/) | 1 | 14.99 | 259 |
| [18 AWG silicone wire, red, 1 foot](https://rotorvillage.ca/18awg-silicone-wire-1-foot/) | 2 | 2.78 | yes |

## 2. Amazon.ca
| Part | Qty | Price |
|---|---|---|
| [YoungRC 8520 motors, 2 CW + 2 CCW, with **75 mm** propellers](https://www.amazon.ca/YoungRC-Coreless-Brushed-Propeller-Quadcopter/dp/B078NL9KQQ) | 1 set | 33.85, 7 left on 2026-12-30 |

The cart must say "8520+75mm prop". The page opens on 55 mm, which is the wrong one.

**Spare set: after the motor test.** If the motors turn out weak, we would not want more of them. A spare set replaces all four, so it may be another brand: 8.5 x 20 mm, 1 mm shaft, 75 mm propellers, 2 CW + 2 CCW.
**If they are too weak:** [Racerstar 8520, black](https://www.racerstar.com/Racerstar-8520-8_5x20mm-53500RPM-Coreless-Motor-Black-Upgrade-for-Eachine-QX80-DIY-Micro-FPV-p-81.html), 7.02 each, 2 CW + 2 CCW, without propellers. Its page shows neither stock nor shipping to Canada, so try the cart first. The [red version](https://www.racerstar.com/Racerstar-8520-8_5x20mm-53500RPM-Coreless-Motor-Red-for-Eachine-QX80-DIY-Micro-FPV-Quadcopter-p-240.html) was sold out on 2026-12-30. Both list 0.4 ohm and 10.6 A stall, which suggests 41 to 45 g at 3.5 V (ESTIMATE). The code would have to limit the throttle, because four of them can draw more than the battery plug's 15 A.
Places to look for the same kind, stock not confirmed: [powerday](https://www.amazon.ca/powerday-Coreless-53000rpm-8-5x20mm-Propeller/dp/B078GGKQDY), [Hobbypower](https://www.amazon.ca/Hobbypower-Coreless-53000rpm-8-5x20mm-Propeller/dp/B076M7G24G), [eBay.ca](https://www.ebay.ca/itm/233999114597) (about 20).

## 3. DigiKey Canada
| Part | Part number | Qty | Price |
|---|---|---|---|
| [Seeed XIAO ESP32-**S3**, without pins](https://www.digikey.ca/en/products/detail/seeed-technology-co-ltd/113991114/19285530) (one is a spare) | 113991114 | 2 | 24.04, in stock on 2026-12-30 |
| [Pin strip, 40 pins](https://www.digikey.ca/en/products/detail/sullins-connector-solutions/PRPC040SAAN-RC/2775214), enough for both | PRPC040SAAN-RC | **1** | 1.85 |

The version with pins already on, 102010634, is on backorder until 4 February 2027. So we solder 14 pins ourselves, on one board. The spare can wait.
**The pins were in the bag after all,** two rows of 7 for each module, and so was a Wi-Fi antenna each. The separate pin strip is now a spare. DigiKey's [sheet](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/6209/Seeed%20113991114.pdf) says "The Pins are no Longer Included", which was wrong for ours.
FedEx for 15.00 was the only shipping option at checkout.
**Not the C5, C3 or C6.** They look the same but have another chip and other pin numbers. "Sense" is the camera version, for later.

## 4. JLCPCB, not yet
Two finished boards and three bare ones. Order only after the motor test and the checklist in [DESIGN.md](DESIGN.md).
The estimate uses their [published fees](https://jlcpcb.com/help/article/pcb-assembly-price): about 71 USD for assembly and parts, 2 to 5 for the boards, 8 to 20 for shipping, then 13% tax.

**Free quote, no order.** The files are in `hardware/board/fab/`. On [jlcpcb.com](https://jlcpcb.com):
1. Upload `gerbers.zip`. Then set these, and leave the rest as it is:
   - Thickness **1.0 mm**.
   - Surface finish **LeadFree HASL**, not OSP. We solder the wires by hand after the factory is done. JLCPCB's [own advice](https://jlcpcb.com/help/article/jlcpcb-surface-finish) gives OSP a shorter life and fewer solderings.
   - Via plating **Not Specified**. The choice is only how the copper in the holes gets started, and ours carry little current each.
   - Confirm production file **Yes**. JLCPCB [adds two or three 1.15 mm holes](https://jlcpcb.com/help/article/how-to-add-tooling-holes-for-pcb-assembly-order) near the corners, to hold the board. They belong in the bare rings around our screw holes.
2. Switch on PCB Assembly: **Economic**, top side, **2** boards assembled, confirm parts placement **Yes**.
3. Upload `parts.csv` as the BOM and `positions.csv` as the CPL file.
4. Compare the preview with `hardware/board/parts.pdf`. Look at the dot of the IMU, the stripe of the diodes and the legs of the MOSFETs.
5. In the cart, pick **Global Standard Direct Line** for shipping. It takes 8 to 12 business days and costs far less than the express couriers. Import tax is paid at checkout with this one. The couriers collect it at the door, with a handling fee. It has limits on weight (1.5 kg) and order value (99 dollars). Pick it again each time, because the cart goes back to UPS.
   Then open the coupons and pick the **SMT** one. Only one counts per order, and the one for shipping does not work with this cheap line.
6. Compare the total with JLCPCB's desktop app, JLCONE. It showed a lower price for this order on 2027-01-02.
7. Write down the price, and stop before paying.

## 5. Later
- **Camera, milestone 6:** XIAO ESP32-S3 Sense, Pre-Soldered (102010635). It plugs into the same sockets. The version without pins was 27.89 at DigiKey and out of stock.

## Local stores
- **[RidgidWare](https://www.engsoc.uwaterloo.ca/ridgidware/)**, the Engineering Society's shop on campus, E7 room 1419: wire, screws, and tools to borrow. Check that it is open over the holidays.
- **Great Hobbies, Kitchener** (Sportsworld): could have a LiPo bag and small screws. Call first.

No local store that I found lists these motors or the flow sensor.

## You also need
- **To borrow:** a lab power supply (3.5 V, 4 A) with clips for the motor test, and a soldering iron with solder for about 26 joints.
- Multimeter, kitchen scale that reads 0.1 g, USB-C cable, USB-C power adapter (30 W charges fastest), safety glasses.
- For the frame: 4 M3 x 12 screws with a round head, no nuts. Soft foam, 3 mm thick, a piece of a few centimetres. Double-sided foam tape, about 1 mm thick, and a rubber band.
- For the motor test: a cable tie 2.5 mm wide, 3 mm at most, and strong tape.
- Black tape, to mark one of the two red wires as minus.
