# Micro Penguin

A small baby penguin robot that waddles on two legs, listens, looks around and talks back. It will stand about 21 cm tall and weigh about as much as a can of soup.

<img src="mechanical/look/penguin_front.png" alt="Light blue baby penguin with a white belly, red feet and a small head tuft, waving one flipper" width="360">

The penguin is an original character. The idea of a small, affordable walking robot comes from [Microduck](https://github.com/pollen-robotics/microduck).

## Where the project is now

**Still being designed. Nothing has been ordered, built or tested on a real robot, so please don't buy parts from this list yet.**

| Piece | Status |
| --- | --- |
| Look | Pictures and a 3D model are done |
| Walking | Works in a simple computer simulation |
| Parts list | Draft, waiting for the circuit board and body to be checked against it |
| Circuit board | Drawn and passes the software checks. Never built, not ready to order |
| Printable body | Second draft: real motor sizes and screw holes are in, not ready to print |
| Software on the robot | First version written and tested in simulation. Not yet run on a real chip |
| Learning to walk | Works in simulation, not yet on a real penguin |

## How it works

- **Legs:** Six small motors, three in each leg. Each one reports its position, so the penguin knows where its feet are.
- **Two small computers:** One in the body only handles balance and walking. One in the head handles the camera, microphone, speaker and Wi-Fi. If the head is busy, the penguin can still keep its balance.
- **Learning to walk:** A simulated penguin practises on a computer until it walks well. What it learned is then copied to the real one.
- **Understanding you:** Set phrases such as "walk forward" are meant to work on the penguin alone. For free conversation, it can get help from a PC on the same Wi-Fi.

The goal is to spend no more than 500 Canadian dollars on parts, circuit board and printing. Tools are extra.

## Find your way around

| Folder | What is inside |
| --- | --- |
| [docs/](docs/) | [Why the penguin is designed this way](docs/concept-design.md), and [how the circuit board works](docs/how-the-circuit-board-works.md) |
| [hardware/](hardware/) | [What to buy, with prices and substitutes](hardware/parts-list.md). [Motor data for the simulation](hardware/servo-data.md). [The circuit board](hardware/pcb/), with factory files and soldering steps. |
| [mechanical/](mechanical/) | How it looks, and later the body to print |
| [firmware/](firmware/) | The software that runs on the penguin: how it works, how to load it, and what is untested |
| [training/](training/) | The simulations that teach it to walk |

The design page came first. Where it disagrees with the parts list, trust the parts list.

## Build order

You can't build a whole penguin from this page yet. This is the order it will follow:

1. **Try the simulation.** It is free and needs no parts. See [training/](training/).
2. **Buy the parts**, once the [parts list](hardware/parts-list.md) is no longer marked as a draft.
3. **Order the circuit board and solder it.** Check its voltages before plugging anything in.
4. **Print one hip joint** and test a real motor in it. Then print the rest.
5. **Load the software** and give each motor its own number, before the legs go together.
6. **Put it together** and weigh it. Above about 420 g, it fell over in simulation.
7. **Teach it to walk**, copy the result over, and take the first steps with a hand ready to catch it.

**Battery safety:** This robot uses a LiPo battery, which can catch fire if it is damaged or charged wrongly. Use a charger made for it, stay nearby while it charges, and stop using it if it swells.

## Licence

Everything here is under the [MIT licence](LICENSE): you may use, change and share it, as long as you keep the licence notice.
