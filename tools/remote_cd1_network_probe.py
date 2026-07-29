from __future__ import annotations

from tools.remote_cd1_motion_probe import connect, sudo_script


def main() -> None:
    client, profile = connect()
    try:
        code, output = sudo_script(
            client,
            profile,
            "sudo -n timeout 5 tcpdump -ni eth1 -c 10 -e "
            "'not ip and not ip6 and not arp' 2>&1 || true",
            timeout=15,
        )
        print(output)
        print(f"EXIT={code}")
    finally:
        client.close()


if __name__ == "__main__":
    main()
