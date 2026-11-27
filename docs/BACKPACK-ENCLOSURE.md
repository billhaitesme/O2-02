# The Jetson backpack — sealed, because he lives on the west coast of Norway

Decided 2026-08-23. **Vents and weatherproofing are mutually exclusive, so the cooling moves
OUTSIDE the sealed volume.** West-coast Norway runs to ~200 wet days a year; a vented box is not a
serious option there, and "vented but baffled" only buys splash resistance.

**Target: IP54** — dust-protected, splash from every direction. Rain and snow yes, hosing him down
no. IP65 is reachable with care but is not required for a dog that walks in weather.

## The precedent

Seeed's **reComputer Industrial** is a fanless, sealed, passively-cooled Orin Nano in an aluminium
case — the same ~25 W this build runs. Sealed passive cooling at this power is not a gamble, it is
the industry-standard answer. This design copies it.

## The build

| element | spec | why |
|---|---|---|
| **One face is metal** | aluminium plate, fins on the OUTSIDE | the wall is the radiator; heat leaves by conduction, not airflow |
| **Thermal path** | pads from the Jetson heatsink AND the XL4015 to that plate | both heat sources reach the outside world |
| **Internal fan** | keep the dev kit's own | in a sealed box it stirs air onto the walls - still useful, just not the main path |
| **Pressure vent** | Gore / ePTFE, ~M12 threaded | see below - the part people miss |
| **Seal** | gasket groove designed IN, O-ring cord | retrofitting a seal to a box drawn without one never quite works |
| **Cable entry** | cable gland, or pot the pass-through | the other classic leak path: the power lead from the dog |
| **Print material** | **ASA or PETG, never PLA** | PLA creeps in sun and goes brittle in the cold |
| **Fasteners** | stainless | coastal air; plated steel will weep rust down a white printed case |

## The pressure vent is not optional

A truly sealed box heats up, its air expands and escapes through some tiny gap — then it cools and
**sucks air back in**. If the outside is wet, it draws water in with it, every cycle. Sealed
enclosures fail this way far more often than they fail from an actual leak. An ePTFE vent passes
air and water vapour while blocking liquid, so the box breathes without drinking. A few dollars.

## What this changes upstream

* The **XL4015 stays** (three already owned) — but it is now cooled by conduction to the plate, not
  by airflow, so it MUST have a thermal path, not just a stick-on sink in still air.
* **Measure it anyway:** full Jetson load, ten minutes, thermocouple on the buck's inductor. Under
  ~60 C and it is settled. This is a bench task, not a calculation.
* The plate is the one part that is easier to buy than to print: a finned aluminium heatsink of
  roughly the box's footprint, bonded or bolted into the printed shell with a gasket.

## Still open

* Whether the dog's own body already shelters a backpack enough to relax any of this — worth
  looking at when he is in front of us, since the Go2's back is not a flat exposed shelf.
* Condensation on cold starts: a sealed box brought from a warm room into Norwegian rain will fog
  internally until it equalises. The ePTFE vent handles it; a desiccant pack is belt-and-braces.

## Candidate bases — do not draw one from scratch

### OPTION A: LooperRobotics "go2 doghead with Insight 9 and Jetson dev kit" (MakerWorld 2687756)

**Files downloaded 2026-08-23.** Free, 425 g, ~11.5 h print, specced PLA. It already assumes almost
exactly this parts list, which is why it is worth starting from:

* **Jetson Orin NX / Nano DevKit** — same carrier form factor as the Orin Nano Super
* **DC-DC buck converter module** — the compartment already exists
* **XT30 female connector** — the same tap connector already bought
* **IPEX Gen 1 to SMA cable + external antenna** — *antennas already routed OUTSIDE the shell*,
  which is the trap that matters (see the shielding note below)
* Mounts with M3x25 x6 to the dog, x4 side locking; M4x8 x2 for the camera

**It is a HEAD mount, not a backpack.** Deliberate trade, not a default: compute sits high and
forward beside the sensors (short cable runs, good for vision) but is more exposed to weather and
impact, and it moves his centre of gravity forward.

**CHECK FIRST — it says Go2 *EDU*, and this is a Go2 *Pro*.** Mounting points may differ. That is
the one thing that could make it not fit at all; confirm before printing 425 g.
**Also confirm the download really contains STEP** and not only STL — a gasket groove cannot be cut
into a mesh without a painful remesh.

**Modifications for Norway:** PLA -> ASA/PETG; gasket groove + O-ring; metal face and external
heatsink; ePTFE pressure vent; cable gland on the XT30 entry; **delete the Insight 9 bay** (the dog
already has the L2 LiDAR and an onboard camera) which frees the volume for a sealed buck bay.

### OPTION B: BotBrain `/hardware` (github.com/botbotrobotics/BotBrain)

STL/STEP/3MF with **Go2-specific mounting adapters**, housing a Jetson and two RealSense D435i.
Snap-fit, PLA, no weatherproofing in the open version (their commercial "Pro" is IP67). Cloning it
on Windows failed twice with "clone succeeded, but checkout failed" — almost certainly the long-path
limit; browse `/hardware` on GitHub directly instead.

## The buck gets its own compartment — and the antennas must stay OUT of it

Bill's plan, and it is right for three reasons at once: EMI, thermal isolation, and fire
containment (a failing buck is the hazard in this box, not the Jetson).

**The trap: a Faraday cage keeps RF out AND in.** An aluminium face plus a copper-sprayed interior
is an excellent Wi-Fi blocker, and the entire point of the Jetson is that it reaches OMEGA-ARC over
the network. **The AX210 antennas must live outside the shielded volume** — external SMA through
sealed bulkheads, which is exactly what the Waveshare kit's IPEX->SMA pigtails are for, and what
Option A already does.

Shielding notes: a floating shield can radiate worse than none, so **ground it**. Copper tape beats
spray for a one-off (even thickness, no adhesion/primer trouble on ASA); spray wins on complex
geometry; copper oxidises, so nickel-over-copper lasts longer. **Do the cheap thing first:** a
ferrite bead on the buck's output and short twisted input/output leads usually beat a shield
outright, for pennies.

### Worth stealing from Option A: the buck is ELEVATED with open space beneath it

Bill's observation, and it is the right instinct — an XL4015 sheds heat off the IC *and* through
the PCB copper, so standing it on standoffs gets convection on **both** faces instead of one. A
board flat against a printed floor is half a heatsink with the other half insulated by plastic.

**Keep the standoffs; the "open underneath" has to change in a sealed box.** In his open design
that gap breathes ambient air. Sealed, the same gap still earns its place as an internal
convection loop, but the heat has to *leave* by conduction — so the buck bay wants its own thermal
path to the shell: standoffs off the floor, thermal pad from the IC (and ideally the inductor) up
to the metal face, and the bay positioned where the Jetson fan's internal circulation reaches it.

Which is the whole sealed-box principle again: **air moves heat around inside, metal moves it
out.** The elevation is for the first job, the pad is for the second, and skipping either leaves
the buck cooking in a plastic pocket.

### Bill's direction (2026-08-23): merge the head housing with a backpack, and swallow the XT30

Take Option A's head shell — which already has the Jetson bay, the buck compartment and external
SMA antennas — and marry it to a rear pack, so the two are one system rather than a choice.

**The point that makes it worth doing: the XT30 tap lives INSIDE.** The dog's rear connector gets
enclosed by the pack, so the battery tap, the fuse and the buck are all within the weatherproof
volume and **no cable is ever exposed to weather.** That removes the leakiest thing on the whole
build — an external power run with a gland at each end — and replaces it with a sealed pocket over
a connector that is already on the dog.

It also splits the load sensibly: **compute forward** where the sensors and short cable runs are,
**power aft** where the battery already is, with one internal run between them. And it keeps the
buck's heat away from the Jetson's.

Open questions for the bench, all needing the dog present: whether the rear XT30 is positioned so a
pack can enclose it without fouling the leg travel; whether a head shell cut for the Go2 EDU fits
the Pro; and how much of the run between the two shells has to cross a moving joint — a flexing
cable run is a wear item and wants a service loop and strain relief on both ends.
