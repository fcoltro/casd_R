# How the interface is laid out, and why

The rules below come from a study of the window as it was, measured on screenshots at 1480 × 920 and 1024 × 700, and of what other programs and guidelines do. New tools should follow them.

## What was wrong

| Found | Now |
| --- | --- |
| 25 sizes of text between 7.6 and 14.5, most of them under 11 | Four: 11, 12.5, 14 and 16 (`ui/theme.rs`, `font`) |
| Many things to click were 16 to 20 high | 24 or more; options and buttons 26, the last row of a dialog 30 |
| The dialog of a command opened over the model and covered other objects | It looks for a free place close to what is selected, and stays there |
| On and off had five colors, and a panel had several filled buttons | One accent color: for what is on, and for the one main button |
| The Display window opened in the middle of the view, over what it changes | Display and Snapping open at the lower right, beside the model |
| The File menu had 22 boxed lines | 10 lines, with Import, Export, Samples and Recent as submenus |
| The last tools of the ribbon were cut off | Groups fold into one button when the window is too narrow |
| The Design button and the tabs did the same | Only the tabs |
| The panel of an object listed area and volume twice, and repeated the action bar | One list of sizes; moving and turning are in the action bar |
| A menu with four themes, three of them dark | A dark and a light one, and a button that switches |
| The configurations table opened over the objects and cut off formulas | It opens at the bottom, and formulas can be read |
| The search for commands was darkened together with the view | Only the view is |

## Where things go

1. **On the model:** the number one is changing, as a handle to drag. Nothing is closer to the eyes.
2. **Beside the model:** the dialog of the running command, and the action bar for the selection. The hand comes from the model and goes back to it, so the way should be short.
3. **Lower right:** settings of the view that show their effect at once. They must not cover it.
4. **Left and right edge:** what stays open, such as the list of objects and the sizes of the selected one.
5. **Top:** what starts something. Many tools, used once each.
6. **Middle, with the view darkened:** only the search for commands, and questions that stop the work.

## A command dialog, from top to bottom

- The name, which is also the handle to move it. A dialog moved by hand opens there from then on, for all commands; a double click on the name ends that.
- One line that says what to click.
- What is picked: a green tick when it will do, yellow when something is missing, and a cross to start over.
- The options. Names at the left, controls in one column, and at the right the key that reaches the option. Two to five short choices lie side by side, longer lists open, yes or no is a switch.
- For surfaces, how they are shown: plain, zebra stripes, highlight lines or curvature. Quality is judged while the options change, not after.
- Cancel and the main button. The main one is wider, always at the right, and pale until enough is picked.
- The result or the reason why there is none. It is below the buttons, so that they do not move.

## Questions that stop the work

- They ask only when work could be lost: closing, and work that was left behind when the program stopped.
- The safe answer is the main button, at the right. What loses work is red and stands apart at the left. Esc changes nothing.
- Nothing behind the question takes the mouse or the keys.

## Results that stay

Marks of a measurement stay in the view after its dialog is closed, and follow the model. A badge at the top says what is measured and how it stands in a few words, and its cross takes the marks away. A result that is older than the model says so.

## Words

Sentence case, no codes: "Group", not "Grp"; "Nothing picked yet", not "0 surface(s)". Keys as they are printed on the keyboard. A tooltip says what happens, the label only names it.

## Sources

- [WCAG 2.2, target size](https://www.w3.org/WAI/WCAG22/Understanding/target-size-minimum.html): at least 24 × 24, or that much room around it.
- [Autodesk Inventor, direct manipulation](https://help.autodesk.com/cloudhelp/2026/ENU/Inventor-Help/files/GUID-B77F3FAC-5837-4C06-823A-735DB508248B.htm): controls at the geometry, with the same value in a panel.
- [Autodesk Alias, general preferences](https://help.autodesk.com/cloudhelp/2026/ENU/Alias-Reference/files/Preferences-menu/GUID-B66AA4D8-D9D2-437E-96AF-771244BC9D86.html): tool windows that remember their state.
- [FreeCAD, design principles](https://freecad.github.io/Website/dev/design/principles/): short ways and targets that are not too small (Fitts's law).
- [Unity Editor, typography](https://unityeditordesignsystem.unity.com/foundations/typography): text from 11 up in a dense desktop program.
