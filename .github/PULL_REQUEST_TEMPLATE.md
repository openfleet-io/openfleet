## Summary
<!-- Briefly describe what this PR changes and why. -->

## Type of Change
- [ ] Bug fix
- [ ] New feature / autonomy module
- [ ] Hardware / autopilot / ROS 2 adapter
- [ ] Documentation or configuration update

## Verification Checklist
- [ ] `cargo fmt --all -- --check` passes
- [ ] `cargo clippy --workspace --all-targets -- -D warnings` passes
- [ ] `cargo test --workspace` passes
- [ ] New dependencies comply with Apache-2.0 / permissive policy in `deny.toml` (no GPL/AGPL)
- [ ] Frontend (`apps/c2-web`) passes `npm run lint` and `npm run build` (if modified)
- [ ] Python (`sdk/python`, `perception/`, `adapters/ros2/`) passes unit tests and `ruff check` (if modified)

## Related Issues / Discussions
<!-- Link any related issues or discussions (e.g. Closes #12). -->
