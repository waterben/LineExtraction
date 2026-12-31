The presets of a detector were tuned on photos with every line marked.

| Preset | Tuned for | What you get |
|--------|-----------|--------------|
| fast | precision, with at least half the recall of balanced | clean results, few false lines |
| balanced | F1, with at most 400 lines per photo of 640 x 480 pixels | the best compromise of finding lines and not inventing them |
| accurate | recall, with at least three quarters of the precision of balanced | most lines, among them short and false ones |

A preset is a starting point. Change one parameter at a time to see its effect.
