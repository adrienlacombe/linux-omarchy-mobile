# Reporting a security problem

Please don't open a public issue for it. Report it privately through GitHub:
<https://github.com/omamobile/omamobile/security/advisories/new>

That form belongs to Omamobile's main repository and covers this one too.
Say that the report is about the kernel.

What helps in a report:

- the device (its codename) and the kernel release (`uname -r`), or the commit;
- the driver or file it is in, if you know;
- the steps that show the problem, and what someone could do with it.

Leave identifying data out, in private reports too: no IMEI, IMSI, serial
number, phone number or MAC address. Use placeholders such as `<SERIAL>`.

If the problem is in upstream Linux as well, please report it there too, as
[Documentation/process/security-bugs.rst](../Documentation/process/security-bugs.rst)
describes.
