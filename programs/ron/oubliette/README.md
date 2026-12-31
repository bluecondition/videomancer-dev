# Oubliette

A full-colour top-down turn-based roguelike: pick a class, explore fogged dungeon floors with pillars, pools and lava, fight with class spells and potions, and slay the dragon on depth 7. The slider aims your heading, and one flip of switch 7 sets you walking that way.

**P12 (Heading):** 8-way heading for steps and attacks: the top of the travel is N, and pushing up from the bottom turns clockwise NE, E, SE, S, SW, W, NW, N. A reticle marks the target cell.

## How to play

- **Start:** pick a class with K1 on the title screen and flip S7.
- **Walk:** aim with the slider, flip S7. You keep walking that way until a wall, a door, an item, the stairs, a monster nearby or a turn of the slider stops you. With a monster near, each flip is one step.
- **Fight:** step into a monster (or let it reach you). Each flip of S7 is then one round of the action on K3:
  - *Attack*: a plain blow.
  - *Defend*: the monster's hit is halved and you get 2 MP back.
  - *Cast*: Warrior Bash, 3 MP: a blow, and the monster loses its own. Mage Fire, 4 MP: a strong hit that ignores armour. Rogue Stab, 2 MP: half the time a double blow. Cleric Heal, 4 MP: half your full HP.
  - *Item*: drink a potion.
  - *Flee*: works half the time, always for the Rogue.
- **Potions** give back half your full HP (S9 at any time, or K3 Item in a fight). With no potion left, full health, or too little MP for a spell you are told so and may choose again; the round is not lost.
- **MP** come back by themselves, one every fourth step.
- **Loot:** swords add 2 attack; chests hold gold, your score, and often a potion. Kills bring levels, and a new level fills HP and MP.
- **Win:** take the stairs down. The dragon sits on depth 7.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Class | Warrior / Mage / Rogue / Cleric | Hero class, picked on the title screen (its stats are shown) |
| K2 | Seed | 0–127 | Which of 128 dungeons you play; the same number brings the same seven levels back. It is read when you start and at every staircase |
| K3 | Action | Attack / Defend / Cast / Item / Flee | What the next S7 flip does in a fight (Cast = the class spell) |
| K4 | Zoom | Far / Wide / Normal / Close | Cell size 16 / 32 / 64 / 128 px |
| K5 | Torch | 0–100 | Light radius 2-8 cells; the top of the travel = no fog |
| K6 | Palette | Colour / Game Boy / Amber / CGA / C64 | Palette theme; Colour tints each depth |
| S7 | Step/Act | A / B | Each flip: walk on, one round of a fight, or start the game |
| S8 | Map | Off / On | Whole-level map view (explored areas) |
| S9 | Potion | A / B | Each flip drinks a potion (not at full health) |
| S10 | Peaceful | Off / On | Monsters stay where they are; one you attack still hits back |
| S11 | New Game | Run / New | Each flip restarts at the title screen |
| P12 | Heading | 0–100 | 8-way heading; the top of the travel is N |

## Presets

Init, Warrior, Mage, Rogue, Cleric. Each class starts in a dungeon of its own; Init is the power-up state.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
