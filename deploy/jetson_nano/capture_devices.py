"""Identify the handed-off UGREEN image node without opening any camera."""
import argparse
import json
from pathlib import Path


def discover(sysfs=Path('/sys/class/video4linux'), dev_root=Path('/dev')):
    devices = []
    for node in sorted(sysfs.glob('video*')):
        try:
            name = (node / 'name').read_text().strip()
            index = int((node / 'index').read_text().strip())
            vendor, product = None, None
            resolved = node.resolve()
            for parent in (resolved,) + tuple(resolved.parents):
                if (parent / 'idVendor').is_file() and (parent / 'idProduct').is_file():
                    vendor = (parent / 'idVendor').read_text().strip().lower()
                    product = (parent / 'idProduct').read_text().strip().lower()
                    break
            devices.append({'device': str(dev_root / node.name), 'name': name,
                            'index': index, 'usb_vendor': vendor, 'usb_product': product,
                            'ugreen_image_candidate': index == 0 and (vendor, product) == ('2b89', '5389')})
        except (OSError, ValueError):
            # A node may disappear during USB disconnect; never select it.
            continue
    return devices


def choose_ugreen(devices):
    matches = [d['device'] for d in devices if d['ugreen_image_candidate']]
    if len(matches) != 1:
        raise ValueError('Expected one UGREEN 2b89:5389 image node; found {}. '
                         'Connect the card to Nano USB 3.0, or specify its verified /dev/videoX path.'.format(len(matches)))
    return matches[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--select-ugreen', action='store_true')
    args = parser.parse_args()
    devices = discover()
    if args.select_ugreen:
        try:
            print(choose_ugreen(devices))
        except ValueError as error:
            parser.exit(2, str(error) + '\n')
    else:
        print(json.dumps(devices, indent=2))


if __name__ == '__main__':
    main()
