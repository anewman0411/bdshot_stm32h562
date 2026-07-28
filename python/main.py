from config import Config

def main():
    config = Config()
    if config.mode.upper() == 'GUI':
        from gui import run_gui
        run_gui(config)
    elif config.mode.upper() == 'CLI':
        from cli import run_cli
        run_cli(config)
    else:
        print("Invalid mode in config: must be GUI or CLI")

if __name__ == '__main__':
    main()