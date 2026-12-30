/** The colors of the 3D view and of the lines on the pictures. They match the tokens
 * in styles/tokens.css. */

/** Background of the 3D view. Numbers like this one are colors in the form 0xRRGGBB. */
export const PAGE = 0xffffff;
/** The main color: ranges of known joints, the ghost, the balls at the tips. */
export const PRIMARY = 0x0e7490;
/** Parts and ranges whose joint the program does not know yet. */
export const NOT_KNOWN = 0xa16207;
/** The boxes that the machine must stay away from. */
export const KEEP_OUT = 0xb83c0b;
/** The rings on the ground. */
export const GROUND = 0xb9bfcd;
/** Two colors that the parts of the machine take in turn, so that neighbors differ. */
export const PARTS = [0x3b4150, 0xd7dae3];
/** How far a side that no camera saw is mixed toward the page color. */
export const UNSEEN_PALE = 0.4;
/** The joints that the open form is about. */
export const MARK = 0x8b5cf6;
/** The line that shows where to measure. */
export const INK = 0x10131c;
/** Brighter than the primary color, because a picture can be dark. */
export const ON_PICTURE = "#22d3ee";
/** Dark edge around lines and balls on a picture, so that they also show on a bright place. */
export const ON_PICTURE_EDGE = "rgba(16, 19, 28, 0.75)";
