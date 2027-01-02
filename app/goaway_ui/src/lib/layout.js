// The footer holds the ESTOP: nothing that floats over the page may reach it
export const FOOTER_H = 58
export const RAIL_W = 56
// Dialogs over the page: the ESTOP stays clickable under them
export const ABOVE_FOOTER = { top: 0, left: 0, right: 0, bottom: FOOTER_H }
export const chatArea = ({ width, height }) => ({ width, height: height - FOOTER_H })
