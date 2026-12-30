# App rules

@AGENTS.md

General rules for any app: money, vehicles, machines, design tools. `AGENTS.md` holds the rules
of this project and wins where the two differ:

- This repository keeps no tests and no automatic test runs, so coding rules 21 and 24 apply
  only as far as `AGENTS.md` allows.
- Merging a finished pull request and deleting its branch need no extra yes. Every other
  publishing or deleting does (coding rule 33).

## GUI rules

### The frame

1. Three to five main places. Each has an icon and one plain word. Same order on every screen.
2. A name says what is behind it. "Setup", not "Live". One name per thing, everywhere.
3. Phone: navigation at the bottom. Tablet and desktop: at the left.
4. Use the parts people know: tabs, lists, switches, sheets, buttons. Invent one thing at most, and make it the thing people remember.
5. Back always works, closes what is on top, and never loses what was typed.

### One screen

6. One screen, one job. If you cannot say it in five words, split it.
7. The most important thing is the biggest and at the top. A person sees the state in two seconds.
8. One filled main button per screen. The others are quieter. A button starts with a verb: "Save changes", not "OK".
9. A button looks like a button, a link like a link, text like text.
10. Cut before you decorate. If nobody misses it, it goes. Details are one tap away.
11. A picture must say something. No picture above a form or a list.

### Look

12. One type family, about five sizes. One spacing step (8) used everywhere.
13. One main colour, one second, one accent. Red only for danger and stop.
14. Never colour alone. Add a word, a sign or an icon.
15. Text contrast at least 4.5 to 1. Large text and icons at least 3 to 1.
16. Things you tap are at least 48 x 48. Keep dangerous ones away from common ones.
17. It must hold at 320 pixels wide, at double text size, sideways, on a tablet, and with a screen reader.
18. Motion shows what changed. Nothing moves just to look busy. Respect "reduce motion".

### Talking back

19. Every tap answers at once. After one second show that work is going on. After ten show how far it is.
20. Every screen has five states: loading, empty, working, error, offline. Design all five.
21. An empty screen says what to do first.
22. An error says what happened and what to do now, next to where it happened. No codes, no blame.
23. Never show an old value as if it were new. Say how old it is. Never show 0 for "unknown".
24. Undo beats "Are you sure?". Ask only before something that cannot be undone.
25. Forms: few fields, sensible values filled in, unit shown, one decision per step, "Step 2 of 5".
26. Ask for a permission when it is needed, and say why.
27. Notify only about what the person must know now. Everything else waits in the app.
28. No tricks: no fake hurry, no hidden cost, no points or prizes where they can hurt someone.

### If it controls something real (money, scooter, machine)

29. STOP is always in sight and works with one tap, without a question. Say exactly what it does not do.
30. Show the state the device reports, not the command you sent. "Asked to stop" is not "stopped".
31. If the connection is lost, the device goes to its safe state by itself. The app says so at once.
32. Set limits first (speed, money, current). The app cannot go past them, and the device checks them too.
33. Starting is harder than stopping. Start needs a deliberate step. No surprise movement after a reconnect or restart.
34. While moving: very few, very large things. Speed, battery, stop. Settings only when standing still.
35. Practice mode and the real thing must look different at a glance.

### If it is a design tool (PCB, CAD)

36. The drawing gets the space. Tools stand at the edges.
37. Unlimited undo. Save by itself. The original file is never overwritten without asking.
38. Automatic steps show a preview and what they would change. The person accepts or refuses.
39. Units are always visible. Click a problem in the list and the drawing jumps to it.
40. Long jobs show progress, can be cancelled, and leave the design whole.
41. Every common command has a key.

## Coding rules

### Before writing

1. Understand first. Read the code and find the cause. No guess fixes.
2. Do the smallest thing that solves it. No features nobody asked for.
3. Look for what is already there before you add. A new dependency needs a good reason.
4. Follow the style of the file you are in.

### Writing

5. Clear names. One function does one job. Short files.
6. Each fact stands in one place: one number, one rule, one text.
7. Logic is separate from screen and hardware, so it can be tested without them.
8. Units in the name: speed_kmh, timeout_s, trace_mm. Money never as a plain float if cents must add up.
9. Comments say why, not what.
10. Delete dead code. Git remembers it.

### When things go wrong

11. Check everything from outside: input, files, network, sensors.
12. Fail loudly and safely. Never swallow an error. If the state is unknown, do nothing risky.
13. Every network or device call has a time limit. Repeat only what is safe to repeat.
14. A lost answer is not a "no". Look what really happened before you send again.
15. Write down what you are about to do before you do it, so a crash can be cleaned up.
16. Plan for: power loss, restart, sleep, no network, a wrong clock, a full disk.
17. Logs say what happened and when. Never keys or private data.

### Real devices and money

18. The device protects itself. Speed limit, watchdog and brake live in the firmware, not in the app.
19. The same command sent twice must not act twice.
20. Test with a simulator, then with the wheels off the ground or play money, then for real and small.

### Testing and shipping

21. For every bug: first a test that fails, then the fix.
22. Test the edges: zero, one, very many, too late, twice, half finished.
23. Run it and look at it before you say it works. Say plainly what was not tested.
24. Automatic style check and tests run before every merge.
25. Small commits. The message says why. Never break the main branch.
26. Keys and passwords never go into the code or into Git.
27. Updates keep old data and old settings working. Never switch something risky on by an update alone.
28. The README says in one minute: what it is, how to start it, how to test it.
29. Version numbers and a short change list in words users understand.

### Working with an AI

30. Say the goal, the limits and how you will check it.
31. It shows proof: a test, a picture, a number. "Should work" does not count.
32. A second look tries to break the work, not to praise it.
33. It never moves money, starts a motor, publishes or deletes without your yes.
