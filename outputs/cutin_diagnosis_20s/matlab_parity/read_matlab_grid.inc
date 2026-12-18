    // The native call above sets the original query axes. Replace only its risk values.
    const char* path = std::getenv("PROBE_GRID_FILE");
    std::FILE* input = path ? std::fopen(path, "r") : nullptr;
    if (!input) return RP_ERR_ARG;
    for (std::size_t i = 0; i < grid_.size(); ++i) {
        if (std::fscanf(input, "%lf", &grid_[i]) != 1 || !std::isfinite(grid_[i])) {
            std::fclose(input);
            return RP_ERR_ARG;
        }
        if ((i + 1) % cfg_.prisk.grid.nx && std::fgetc(input) != ',') {
            std::fclose(input);
            return RP_ERR_ARG;
        }
    }
    const bool no_extra_values = std::fscanf(input, " %*c") == EOF;
    std::fclose(input);
    if (!no_extra_values) return RP_ERR_ARG;
