export {};

declare global {
  interface Window {
    mavGuiDesktop?: {
      onCloseRequested: (cb: () => void) => () => void;
      holdClose: () => void;
      allowClose: () => void;
    };
  }
}
