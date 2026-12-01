# autoware_utils_system

## Overview

The **autoware_utils** library is a comprehensive toolkit designed to facilitate the development of autonomous driving applications.
This package provides essential utilities for system.
It is extensively used in the Autoware project to handle common tasks such as performance monitoring and error handling.

## Design

- **`backtrace.hpp`**: Prints backtraces for debugging.
- **`get_package_share_path.hpp`**: Finds the share directory of a package. Works on Humble, Jazzy and Lyrical.
- **`lru_cache.hpp`**: Implements an LRU (Least Recently Used) cache.
- **`stop_watch.hpp`**: Measures elapsed time for profiling.
