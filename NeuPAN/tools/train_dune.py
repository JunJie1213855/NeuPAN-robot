"""Train DUNE and export a matching NPTF model from a YAML configuration."""

import argparse
import math
from pathlib import Path
import os

import yaml


DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config" / "dune_burger.yaml"
TRAINING_FIELDS = {
    "data_size", "data_range", "batch_size", "epoch", "valid_freq",
    "save_freq", "lr", "lr_decay", "decay_freq", "save_loss",
}


def resolve_path(value, base):
    """Resolve config paths against their YAML location, independently of cwd."""
    path = Path(value).expanduser()
    return (base / path).resolve() if not path.is_absolute() else path.resolve()


def load_config(config_file):
    with config_file.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError("Training configuration must be a YAML mapping")

    robot_file = resolve_path(config["robot_config"], config_file.parent)
    with robot_file.open(encoding="utf-8") as stream:
        robot_config = yaml.safe_load(stream)
    if not isinstance(robot_config, dict) or not isinstance(robot_config.get("robot"), dict):
        raise ValueError("robot_config must contain a robot mapping")

    training = config.get("training")
    if not isinstance(training, dict):
        raise ValueError("training must contain the DUNE training parameters")
    unknown = training.keys() - TRAINING_FIELDS
    if unknown:
        raise ValueError(f"Unknown training fields: {sorted(unknown)}")
    for name in ("data_size", "batch_size", "epoch", "valid_freq", "save_freq", "decay_freq"):
        value = training.get(name)
        if type(value) is not int or value < 1:
            raise ValueError(f"training.{name} must be a positive integer")
    # Upstream uses an explicit 80/20 split whose integer lengths must sum
    # to the sample count. A multiple of five makes that split exact.
    if training["data_size"] % 5 != 0:
        raise ValueError("training.data_size must be a multiple of 5 for the 80/20 split")
    bounds = training.get("data_range")
    if not isinstance(bounds, list) or len(bounds) != 4:
        raise ValueError("training.data_range must be [xmin, ymin, xmax, ymax]")
    if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in bounds):
        raise ValueError("training.data_range must contain finite numbers")
    if bounds[0] >= bounds[2] or bounds[1] >= bounds[3]:
        raise ValueError("training.data_range minimums must be below maximums")
    for name in ("lr", "lr_decay"):
        value = training.get(name)
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"training.{name} must be finite and positive")
    if type(config.get("num_threads")) is not int or config["num_threads"] < 1:
        raise ValueError("num_threads must be a positive integer")
    if type(config.get("seed")) is not int or not 0 <= config["seed"] < 2**32:
        raise ValueError("seed must be an integer in [0, 2**32)")
    if type(training.get("save_loss", False)) is not bool:
        raise ValueError("training.save_loss must be a boolean")
    filename = config.get("export", {}).get("filename")
    if not isinstance(filename, str) or Path(filename).name != filename or not filename.endswith(".bin"):
        raise ValueError("export.filename must be a .bin filename without a directory")
    return config, robot_config


def run(config_file, output_override):
    config, robot_config = load_config(config_file)
    output_dir = (
        Path(output_override).expanduser().resolve()
        if output_override else resolve_path(config["output_dir"], config_file.parent)
    )
    if output_dir.exists() and (not output_dir.is_dir() or any(output_dir.iterdir())):
        raise FileExistsError(
            f"Training output already contains files: {output_dir}. "
            "Choose a new --output-dir to keep the previous run."
        )

    # Set CPU thread limits before importing the numerical libraries.
    threads = config["num_threads"]
    os.environ["OMP_NUM_THREADS"] = str(threads)
    os.environ["MKL_NUM_THREADS"] = str(threads)
    import numpy as np
    import torch
    from neupan import configuration
    from neupan.blocks import DUNETrain, ObsPointNet
    from neupan.configuration import np_to_tensor
    from neupan.robot import robot
    from export_dune_weights import export

    np.random.seed(config["seed"])
    torch.manual_seed(config["seed"])
    torch.set_num_threads(threads)
    configuration.device = torch.device("cpu")

    footprint = robot(**robot_config["robot"])
    network = ObsPointNet(2, len(footprint.G))
    output_dir.mkdir(parents=True, exist_ok=True)
    snapshot = output_dir / "training_config.yaml"
    snapshot.write_text(yaml.safe_dump(robot_config, sort_keys=False), encoding="utf-8")

    # Export uses the saved geometry snapshot, so later edits to the source
    # YAML cannot relabel this checkpoint as belonging to a different robot.
    run_config = dict(config, robot_config=snapshot.name, output_dir=".")
    (output_dir / "run_config.yaml").write_text(
        yaml.safe_dump(run_config, sort_keys=False), encoding="utf-8"
    )
    trainer = DUNETrain(
        network, np_to_tensor(footprint.G), np_to_tensor(footprint.h), str(output_dir)
    )
    trainer.start(**config["training"])

    # Save the final epoch even when it is not divisible by save_freq.
    checkpoint = output_dir / f"model_{config['training']['epoch']}.pth"
    torch.save(network.state_dict(), checkpoint)
    binary = output_dir / config["export"]["filename"]
    export(str(checkpoint), str(binary), str(snapshot))
    print(f"Python checkpoint: {checkpoint}")
    print(f"C++ checkpoint: {binary}")
    print(f"Robot configuration: {snapshot}")
    return checkpoint, binary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", type=Path, default=DEFAULT_CONFIG,
        help=f"Training YAML (default: {DEFAULT_CONFIG})",
    )
    parser.add_argument(
        "--output-dir", help="Override output_dir using an absolute or cwd-relative path"
    )
    args = parser.parse_args()
    try:
        run(args.config.expanduser().resolve(), args.output_dir)
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f"Training failed: {error}\n")


if __name__ == "__main__":
    main()
