"""Export the runtime catalog or explicitly apply a reviewed schema revision."""
import argparse
from pathlib import Path
import yaml
from .interface import export_interface


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("cw-driver.yml"))
    parser.add_argument("--apply-to-twin", help="Explicit setup operation; never performed during driver startup")
    parser.add_argument("--expected-revision", help="Reviewed twin.driver.get_revision() token")
    args = parser.parse_args(argv)
    manifest = export_interface()
    args.output.write_text(yaml.safe_dump(manifest, sort_keys=False))
    if args.apply_to_twin:
        if not args.expected_revision:
            parser.error("--apply-to-twin requires --expected-revision")
        from cyberwave import Cyberwave
        cw = Cyberwave(source_type="edge")
        try:
            twin = cw.twins.get(args.apply_to_twin)
            twin.driver.set_schema(manifest, merge=True, expected_revision=args.expected_revision)
        finally:
            cw.disconnect()
    print(f"Wrote {args.output}")


if __name__ == "__main__":
    main()
