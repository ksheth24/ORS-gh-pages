# Stinger Tug Remote Development

Connect the tug to the lab Ethernet switch, then use Tailscale and SSH from Ubuntu, macOS, or Windows. A maintainer should first confirm the Pi is configured for Ethernet DHCP, SSH, and Tailscale.

## 1. Power the tug

Place the tug on a dry bench. With power off, disconnect the LiPo and both ESC power connectors before remote coding. Use **one** power method:

- **Assembled tug:** With the vehicle switch and bench supply output off, plug the supply into the wall. Have a mentor confirm the voltage, current limit, and polarity, then connect the approved XT60 lead to the mainboard. Enable the supply output and turn the vehicle switch on.
- **Isolated Pi:** With the mainboard/HAT and other power paths disconnected, connect the Pi's official 5.1 V / 3 A USB-C supply and plug it into the wall. Mainboard sensors are unavailable in this setup.

Do not combine USB-C and mainboard power. Wait for the Pi to boot.

## 2. Plug in Ethernet

1. Plug an Ethernet cable into the tug's **RJ45 connector** and an active port on the lab Ethernet switch. The tug connector must be connected internally to the Pi.
2. Confirm the switch is powered, its network uplink is connected, and the port's link light comes on. The upstream network must provide DHCP and internet access.
3. Ask the maintainer to confirm the tug has received a wired IP address. If needed, use a display and keyboard on the Pi to check:

   ```bash
   ip -4 -br addr
   ip route
   ```

Use the Ethernet interface's address, commonly on `eth0`. If no address appears, have the maintainer check the cable, switch port, DHCP, and any required campus device registration.

## 3. Set up Tailscale and connect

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

If the Pi is not enrolled yet, a maintainer must install the Linux client on the **Pi host**, run `sudo tailscale up`, and authenticate it into the MRG tailnet. `tailscale ip -4` on the Pi shows its address. Keep regular OpenSSH enabled for the login above.

For additional account and optional SSH-key instructions, refer to the **MRG Simulation PC startup instructions in the MRG Notion**, substituting the tug's details. Ask a board member for that page if needed.

## 4. Develop and shut down

In VS Code, use **Remote-SSH: Connect to Host…** with the same username and tug address, then open your workspace on the Pi. See the [project README](../../README.md) for the software workflow and [Stinger installation instructions](https://github.com/gt-marine-robotics-group/stinger-software/blob/multi-vehicle/INSTALL.md) for dependencies. Keep propulsion disabled during remote coding.

When finished, stop running nodes and coordinate with other users before shutting down from an authorized Pi account:

```bash
sudo shutdown -h now
```

Wait for shutdown to complete before removing tug power. Leave the shared Ethernet switch running.
