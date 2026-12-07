# Pulp Diag

A/B test copy of Pulp v1.0.3, made to compare cleaner linework and flats on hardware. **S11 is Lines Raw / Clean** and **S9 is Flats Raw / Clean**. Panels and Spot are not in this copy: they were removed to make room.

- **Lines Raw:** Pulp's linework as it ships, a Roberts edge test on the raw luma.
- **Lines Clean:** the luma is smoothed first, over 8-pixel cells and down the screen. Ink lines are drawn where that smoothed tone crosses one of four levels, if the slope there is steep enough. The lines follow the contours and stop flickering with camera noise.
- **Flats Clean:** with **S8 Posterize** on, the comic flats are built from the smoothed luma, so their borders stop boiling. With S8 off it does nothing: the halftone keeps the raw luma and its detail.

K5 Linework sets the slope gate in Clean (the edge threshold in Raw), and the line weight in both. Every other control is Pulp's. Clean is sparser than Raw at the top of K5: it draws contours, not texture.

The filter strength is fixed, so SD and 720p look softer relative to the picture than 1080p. The colour of the flats still comes from the raw pixel.
