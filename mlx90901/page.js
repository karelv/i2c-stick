// MLX90901 page (docs/mio-site-plan.md §5.3). mount() runs on every visit (soft navigation loads this module once);
// it returns the cleanup. Check communication and the console are wired by mio.js and <mio-scpi-console>.
export function mount({ root, link }) {
  const off = link.on('state', () => {
    // enable/disable this page's own controls here (none yet)
  });
  return () => off();
}
