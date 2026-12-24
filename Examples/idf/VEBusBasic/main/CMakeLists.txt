# "vebus" comes from components/vebus (this repository). In your own project add it
# with the component manager instead, e.g. main/idf_component.yml:
#   dependencies:
#     vebus:
#       git: https://github.com/GitNik1/VEBus.git
#       version: v2.0.0
idf_component_register(SRCS "main.cpp"
                       REQUIRES vebus)
