# AXI Stream Asynchronous FIFO - written by ChatGPT 5

Prompt:
```
Write an AXI stream asynchronous fifo in SystemVerilog and a corresponding transactional testbench to verify it
```


Took me an hour to vibe-debug it, and it works!
[Full chat with debugging](https://chatgpt.com/share/689566b0-f5a8-800e-b6a1-5638e99860b0)

## To run with Vivado Xsim

```sh
xvlog --sv axis_async_fifo.sv tb_axis_async_fifo.sv
xelab tb_axis_async_fifo -debug typical -s tb_axis_async_fifo_sim
xsim tb_axis_async_fifo_sim -runall
```

## Most interesting bits (all done by chatgpt without asking):

* It identified CDC is needed, chose gray coding
* Transactional testbench with driver/monitor/scoreboard
* Ready is randomized with a probability of 75%
* Assertion to check if valid is held constant throughout !ready
* Clock periods are 3.5 and 5 nanoseconds (not multiples of each other)