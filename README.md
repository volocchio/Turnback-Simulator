# Turnback Simulator

Engine-failure turnback envelope simulator — visualizes the safe-return zone (heart-shaped envelope) when an engine fails after takeoff.

## Features

- **3D + 2D visualization** of the turnback envelope at various failure altitudes
- **Physics-based simulation**: zero-thrust glide, coordinated turns, load factor effects, stall warning
- **Wind effects**: wind speed and direction relative to runway heading
- **Runway model**: optional finite-length runway with landing-flap auto-deploy and forward slip
- **Optimizer**: recommends best bank angle, turn direction, and flap strategy for maximum turnback altitude
- **Aircraft library**: supports single-engine aircraft from the OEM database

## Live Demo

https://turnback.voloaltro.tech

## Local Development

### Setup

```bash
# Clone and install dependencies
git clone https://github.com/volocchio/Turnback-Simulator
cd Turnback-Simulator
pip install -r requirements.txt
```

### Run Locally

```bash
streamlit run turnback_app.py
```

Open http://localhost:8501 in your browser.

### Docker

```bash
docker compose up --build
```

The app runs on `http://127.0.0.1:8510` (or your Caddy reverse proxy).

## Deployment

### Deploy to VPS

```bash
git add .
git commit -m "Your message"
.\deploy.ps1
```

The deploy script handles:
- `git push` to GitHub
- SSH into VPS
- `git pull` in the repo directory
- `docker compose up --build` to rebuild and restart containers

## Physics & Model

### Core Equations

1. **Glide path** (zero thrust, constant speed):
   ```
   sin(γ) = -D / W
   altitude rate = V_TAS · sin(γ) = -V_TAS · D / W
   ```
   Bank does not appear in that force balance. It raises D, because
   CL = nz·W / (q·S) with nz = 1/cos(φ). A speed change adds
   (V₁² − V₂²) / (2g) of altitude on top of the drag term.

2. **Load factor in turn**:
   ```
   nz = 1 / cos(bank)
   CL_turn = nz * W / (q * S)
   Vs_turn = Vs_clean * √(nz)
   ```

3. **Turn radius**:
   ```
   R = V_TAS² / (g * tan(bank))
   ```

4. **Best glide speed** (max L/D):
   ```
   CL_opt = √(CDo / k)
   L/D_max = CL_opt / (2·CDo)
   V_bg = √(2·nz·W / (ρ·S·CL_opt))
   ```

5. **Atmosphere model**: ISA with arbitrary deviation, field elevation, Mach effects

### Configuration

- Aircraft library in `engine/aircraft_config.py`
- Aerodynamic coefficients (CDo, Clmax, Oswald efficiency)
- Flap and gear drag increments (ΔCDo_flap, ΔCDo_gear)
- Prop drag options (feathered, windmilling, stopped)

## Scoring notes

- **Overrun = failure.** A return that reaches the runway but touches down so far along it that the braking rollout (v^2 / 2 g mu, mu = 0.3 x friction) runs off the end is scored as a failed return, with the overrun distance reported. The smart aim point leaves `TOUCHDOWN_AIM_ALLOWANCE_FT` (100 ft) of slack beyond the computed rollout so a return that only just stops is not scored as a miss. The UI shows the stopping margin at the critical altitude and lists "too high to stop" bands (the model does not slip or orbit to dump energy when high, so these are conservative).
- **Winds-aloft direction.** Blank or 0 = speed only (as before); 1-359 = bearing the wind blows from; 360 = due north. See `engine/wind_input.py`.
- **Takeoff flap** is not an input (it never changed the simulation); the data card only shows takeoff-flap rows for a result that carries one.

## Security headers

Streamlit cannot set response headers. The proposed Caddy block (HSTS, X-Frame-Options, nosniff, Referrer-Policy, Permissions-Policy and a Report-Only CSP) is in `deploy/caddy-turnback-headers.snippet`. It is not applied by deploying the app; add it to the Caddy site block by hand.

## References

- **POH Data**: aircraft-specific stall speeds, L/D envelope
- **Physics**: Standard glide-envelope theory + load-factor corrections
- **ISA Model**: ICAO Standard Atmosphere with user-configurable offsets

## Author

Built for Tamarack Aviation by volocchio team.

## License

Internal use only.
