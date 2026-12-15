# Releasing `adapter-robot-ubtech-cruzr-s2` (Forge 2.x)

1. Verify `pyproject.toml`, `src/robots_ubtech_cruzr_s2/__init__.py`, `nodes/robots_ubtech_cruzr_s2/pyproject.toml`, `skill-template/skill.yaml`, and `CHANGELOG.md` share the exact release version (`X.Y.Z`, major `>= 2`).
2. Run local & CI gates:
   ```bash
   uv lock --check
   uv sync --frozen --extra test
   uv run --extra test python -m unittest discover -s tests -v
   uv run --extra test python -m unittest discover -s scripts -p test_release_line.py -v
   uv build
   ```
3. Merge to `main`, then create and push an annotated tag:
   ```bash
   git tag -a v2.0.0 -m "Release v2.0.0 (Forge 2.x)"
   git push origin v2.0.0
   ```
4. `.github/workflows/release.yml` validates `scripts/check_release_line.py --line 2.x` and publishes GitHub Release **`v2.0.0 (Forge 2.x)`**.
