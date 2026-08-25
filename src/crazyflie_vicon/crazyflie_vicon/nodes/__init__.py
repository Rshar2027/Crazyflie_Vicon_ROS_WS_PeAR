"""ROS 2 entry points.

One module per executable. Each is deliberately thin: it declares parameters,
builds the node, and hands off to the analysis or flight code in the package
above. Keeping the ROS boundary this narrow is what let the flight logic move
across from the standalone scripts unchanged, and therefore still trusted.
"""
