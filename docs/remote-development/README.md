# Stinger Tug Remote Development

Connect the tug to the lab Ethernet switch, then use Tailscale and SSH from Ubuntu, macOS, or Windows. A maintainer should first confirm the Pi is configured for Ethernet DHCP, SSH, and Tailscale.

## 1. Power the tug

Place the tug on a dry bench. With power off, disconnect the LiPo and both ESC power connectors before remote coding. Use **one** power method:

- **Assembled tug:** With the vehicle switch and bench supply output off, plug the supply into the wall. Have a mentor confirm the voltage, current limit, and polarity, then connect the approved XT60 lead to the mainboard. Enable the supply output and turn the vehicle switch on.
- **Isolated Pi:** With the mainboard/HAT and other power paths disconnected, connect the Pi's official 5.1 V / 3 A USB-C supply and plug it into the wall. Mainboard sensors are unavailable in this setup.

Do not combine USB-C and mainboard power. Wait for the Pi to boot.

## 2. Connect to the campus network using DHCP

1. Register the **Pi's Ethernet MAC address** in the [LAWN portal](https://portal.lawn.gatech.edu/), rather than its Wi-Fi MAC or your laptop's MAC. Ethernet uses **Wired LAWN**; **GTother** is the Wi-Fi option in [GT's network guidance](https://getonline.gatech.edu/other).
2. Plug an Ethernet cable into the tug's **RJ45 connector** and the active campus wall port. The connector must be wired internally to the Pi. A lab switch can be used if its uplink and device access work; if DHCP fails through the switch, test directly at the wall port.
3. Set the Pi's wired IPv4 configuration to **Automatic (DHCP)**, then unplug/reconnect Ethernet after registration. Let the campus network assign the IP, gateway, and DNS settings.
4. Using a local display/keyboard or an existing administrator session, check **on the Pi**:

   ```bash
   ip -br link
   ip -4 -br addr
   ip route
   ```

Use the Ethernet interface's address, commonly on `eth0`, and confirm a default route exists. No IPv4 address or only `169.254.x.x` means DHCP has not supplied a usable address. Check the registered MAC, cable, and campus port with the maintainer before installing Tailscale. The campus DHCP address and the later Tailscale address are separate.

## 3. Correct the Pi's clock before downloading

An incorrect date can cause HTTPS certificate checks to fail when downloading Tailscale. **On the Pi**, check `date` against your phone or laptop. First try automatic synchronization:

```bash
sudo timedatectl set-ntp true
timedatectl status
```

If the date is still wrong, replace `YYYY-MM-DD HH:MM:SS` below with the **current Atlanta date and time** from your phone/laptop, then run:

```bash
sudo timedatectl set-timezone America/New_York
sudo timedatectl set-ntp false
sudo timedatectl set-time 'YYYY-MM-DD HH:MM:SS'
sudo timedatectl set-ntp true
date
```

Confirm the displayed date/time is correct, then retry the download. Keep automatic synchronization enabled. See the [timedatectl reference](https://www.freedesktop.org/software/systemd/man/latest/timedatectl.html).

## 4. Install and sign in to Tailscale on the Pi

**One-time maintainer setup, on the Pi host OS**, after DHCP/internet and the clock are correct:

```bash
curl -fsSL https://tailscale.com/install.sh | sh
sudo systemctl enable --now tailscaled
sudo tailscale up
```

**Sign the Pi into Tailscale:** Open the URL printed by `tailscale up` in a browser on your laptop and authenticate into the maintainer-approved **MRG tailnet**. This authorizes the Pi; signing in to Tailscale only on your laptop does not enroll the Pi. Complete any device approval, then check on the Pi:

```bash
tailscale status
tailscale ip -4
```

If the Pi is already enrolled in the correct tailnet, reuse it. Keep regular OpenSSH enabled. Use the [official Linux installation instructions](https://tailscale.com/docs/install/linux) if installation needs troubleshooting.

## 5. Connect from your laptop

1. **Install Tailscale on your laptop.** On macOS or Windows, download it from [tailscale.com/download](https://tailscale.com/download). On Ubuntu, use the [official Linux installer](https://tailscale.com/docs/install/linux):

   ```bash
   curl -fsSL https://tailscale.com/install.sh | sh
   sudo tailscale up
   ```

2. **Sign in or create a Tailscale account.** On Ubuntu, open the login URL printed by the command. On macOS/Windows, sign in through the app and keep it connected.
3. **Request tug access.** Send an MRG board member your Tailscale account email and the tug's name. They must share **this tug's Pi** with you; a simulation-PC invitation does not grant tug access.
4. **Accept the share invitation** using the same account connected on your laptop. Find the tug in your Tailscale app and copy its Tailscale IP. If the CLI is available, `tailscale status` also lists it.
   Your laptop only needs to be signed in to Tailscale; you do not need to share it.
5. **Get a personal Linux account** on the tug from the maintainer. Tailscale access and the Linux login are separate.
6. **Connect from your laptop's Terminal or PowerShell:**

   ```bash
   ssh your_username@TUG_TAILSCALE_IP
   ```

Replace the placeholders with your tug username and the IP shown in your Tailscale client. Verify the host fingerprint with the maintainer, then enter your personal password; typed characters are hidden. **Do not use the simulation PC's `100.65.123.91` address.**

**For board members:** In the [Tailscale Machines admin page](https://login.tailscale.com/admin/machines), find the tug's Pi → **… → Share → Share by email**, then enter the student's email. Confirm the access policy permits SSH on TCP port 22. See [machine sharing](https://tailscale.com/docs/features/sharing).

For additional account and optional SSH-key instructions, refer to the **MRG Simulation PC startup instructions in the MRG Notion**, substituting the tug's details. Ask a board member for that page if needed.

## 6. Develop and shut down

In VS Code, use **Remote-SSH: Connect to Host…** with the same username and tug address, then open your workspace on the Pi. See the [project README](../../README.md) for the software workflow and [Stinger installation instructions](https://github.com/gt-marine-robotics-group/stinger-software/blob/multi-vehicle/INSTALL.md) for dependencies. Keep propulsion disabled during remote coding.

When finished, stop running nodes and coordinate with other users before shutting down from an authorized Pi account:

```bash
sudo shutdown -h now
```

Wait for shutdown to complete before removing tug power. Leave the shared Ethernet switch running.
